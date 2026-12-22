#include "nvidia_pipeline.hpp"
#include "detector.hpp"
#include "log_macros.h"
#include <chrono>
#include <algorithm>
#include <unordered_map>

int NvidiaPipeline::init(const std::string& model_path) {
    return detector_.Init(model_path, num_labels_);
}

namespace {
// 主图 + ROI 结果合并后的 NMS 去重（按 IoU，分类无关）。
// 方案1：同一目标（IoU>阈值）时，完整帧框（from_roi=false）优先于 ROI 框（from_roi=true），
// 与置信度无关——ROI 框可能不完整（只框住目标一部分），完整帧框通常更完整，应被优先保留；
// ROI 仅补充完整帧漏检的目标。故排序时完整帧框在前，ROI 框在后，NMS 抑制后到的重叠框。
std::vector<DetectorRetData> nmsMerge(const std::vector<DetectorRetData>& dets, float iou_thres) {
    std::vector<DetectorRetData> result;
    std::vector<int> order(dets.size());
    for (size_t i = 0; i < dets.size(); i++) order[i] = (int)i;
    std::sort(order.begin(), order.end(), [&dets](int a, int b) {
        // 完整帧框优先；同来源时按置信度从高到低
        if (dets[a].from_roi != dets[b].from_roi)
            return dets[a].from_roi < dets[b].from_roi;  // false(完整帧) 排前
        return dets[a].confidence > dets[b].confidence;
    });
    std::vector<bool> suppressed(dets.size(), false);
    for (size_t oi = 0; oi < order.size(); oi++) {
        int i = order[oi];
        if (suppressed[i]) continue;
        DetectorRetData kept = dets[i];
        for (size_t oj = oi + 1; oj < order.size(); oj++) {
            int j = order[oj];
            if (suppressed[j]) continue;
            const auto& a = dets[i];
            const auto& b = dets[j];
            int ix1 = std::max(a.xmin, b.xmin), iy1 = std::max(a.ymin, b.ymin);
            int ix2 = std::min(a.xmax, b.xmax), iy2 = std::min(a.ymax, b.ymax);
            int iw = ix2 - ix1, ih = iy2 - iy1;
            if (iw <= 0 || ih <= 0) continue;
            float inter = (float)(iw * ih);
            float aarea = (float)((a.xmax - a.xmin) * (a.ymax - a.ymin));
            float barea = (float)((b.xmax - b.xmin) * (b.ymax - b.ymin));
            float iou = inter / (aarea + barea - inter + 1e-6f);
            if (iou > iou_thres) {
                suppressed[j] = true;
                // 同目标同时被全图和 ROI 检测到：跨来源重叠时标记 both_roi
                if (a.from_roi != b.from_roi) kept.both_roi = true;
            }
        }
        result.push_back(kept);
    }
    return result;
}

// NVIDIA batch 流水线阶段耗时统计（仅 NVIDIA 平台，用于定位帧率瓶颈）
struct NvidiaTiming {
    int count = 0;
    long long frames = 0;
    double pre_ms = 0.0;
    double forward_ms = 0.0;
    double post_ms = 0.0;
    std::chrono::steady_clock::time_point last_print;

    // 最近一个 batch 的 pre/forward 耗时（供 postProcess 组合出完整单 batch 耗时）
    double last_pre_ms = 0.0;
    double last_forward_ms = 0.0;
    int last_batch = 0;

    NvidiaTiming() : last_print(std::chrono::steady_clock::now()) {}

    void print_if_due() {
        auto now = std::chrono::steady_clock::now();
        if (now - last_print < std::chrono::milliseconds(5000)) return;
        if (count > 0) {
            double avg_frames = (double)frames / count;
            LOG_DEBUG("[nvidia-batch] avg_frames=%.1f  pre=%.2fms  forward=%.2fms  post=%.2fms  (batches=%d)",
                     avg_frames, pre_ms / count, forward_ms / count, post_ms / count, count);
        }
        count = 0;
        frames = 0;
        pre_ms = forward_ms = post_ms = 0.0;
        last_print = now;
    }
};
NvidiaTiming g_nvidia_timing;
}

int NvidiaPipeline::preprocessAndForward(
    std::vector<BatchFrameData>& batch_frames,
    InferResult& result) {
    std::lock_guard<std::mutex> lock(mtx_);

    int n = (int)batch_frames.size();
    std::vector<cv::Mat> images(n);
    for (int i = 0; i < n; i++) {
        images[i] = batch_frames[i].mat;
    }

    auto t_pre = std::chrono::steady_clock::now();
    int ret = detector_.pre_process(images);
    if (ret != 0) {
        LOG_ERROR("[nvidia] pre_process failed");
        return ret;
    }
    auto t_fwd = std::chrono::steady_clock::now();

    // 双缓冲流水线：pre_process 已把当前批 letterbox 写入一个槽位，
    // 此期间 GPU 正在推理上一批。现在同步等待上一批 GPU 完成，使其输出就绪。
    ret = detector_.sync_batch();
    if (ret != 0) {
        LOG_ERROR("[nvidia] sync_batch failed");
        return ret;
    }

    // 首个 batch：没有上一批可产出，仅提交当前批并缓存其元数据，返回空 result。
    if (!has_prev_) {
        ret = detector_.submit_batch();
        if (ret != 0) {
            LOG_ERROR("[nvidia] submit_batch failed");
            return ret;
        }
        prev_batch_ = batch_frames;
        has_prev_ = true;

        result.batch_size = 0;
        result.frames.clear();
        result.camera_ids.clear();
        result.detections.clear();
        g_nvidia_timing.count++;
        g_nvidia_timing.frames += 0;
        g_nvidia_timing.pre_ms += std::chrono::duration<double, std::milli>(t_fwd - t_pre).count();
        g_nvidia_timing.forward_ms += 0.0;
        g_nvidia_timing.last_pre_ms = std::chrono::duration<double, std::milli>(t_fwd - t_pre).count();
        g_nvidia_timing.last_forward_ms = 0.0;
        g_nvidia_timing.last_batch = n;
        return 0;
    }

    // 产出上一批的检测中间数据（pparams + 原始输出），随 result 传给 post 线程。
    // 必须在 submit_batch(当前批) 之前完成，避免当前批 d2h 覆盖上一批输出。
    detector_.export_batch_data(result.nvidia_pparams, result.nvidia_output);

    // 提交当前批（异步，h2d+enqueue+d2h 排队返回，不阻塞），与下一次 letterbox 重叠。
    ret = detector_.submit_batch();
    if (ret != 0) {
        LOG_ERROR("[nvidia] submit_batch failed");
        return ret;
    }
    auto t_end = std::chrono::steady_clock::now();

    // 上一批元数据构建 result。
    int pn = (int)prev_batch_.size();
    result.frames.resize(pn);
    result.camera_ids.resize(pn);
    result.img_time_secs.resize(pn);
    result.img_time_nsecs.resize(pn);
    result.receive_local_ms_list.resize(pn);
    result.roi_parent_slots.resize(pn);
    result.roi_offset_xs.resize(pn);
    result.roi_offset_ys.resize(pn);
    result.batch_size = pn;
    result.detections.clear();

    for (int i = 0; i < pn; i++) {
        result.frames[i] = prev_batch_[i].mat;
        result.camera_ids[i] = prev_batch_[i].camera_id;
        result.img_time_secs[i] = prev_batch_[i].img_time_sec;
        result.img_time_nsecs[i] = prev_batch_[i].img_time_nsec;
        result.receive_local_ms_list[i] = prev_batch_[i].receive_local_ms;
        result.roi_parent_slots[i] = prev_batch_[i].roi_parent_slot;
        result.roi_offset_xs[i] = prev_batch_[i].roi_offset_x;
        result.roi_offset_ys[i] = prev_batch_[i].roi_offset_y;
    }

    // 缓存当前批元数据，供下一次调用产出。
    prev_batch_ = batch_frames;
    has_prev_ = true;

    g_nvidia_timing.count++;
    g_nvidia_timing.frames += pn;
    g_nvidia_timing.pre_ms += std::chrono::duration<double, std::milli>(t_fwd - t_pre).count();
    g_nvidia_timing.forward_ms += std::chrono::duration<double, std::milli>(t_end - t_fwd).count();
    g_nvidia_timing.last_pre_ms = std::chrono::duration<double, std::milli>(t_fwd - t_pre).count();
    g_nvidia_timing.last_forward_ms = std::chrono::duration<double, std::milli>(t_end - t_fwd).count();
    g_nvidia_timing.last_batch = pn;

    return 0;
}

int NvidiaPipeline::postProcess(InferResult& result) {
    // 使用 result 内携带的 per-batch 数据（nvidia_pparams / nvidia_output），
    // 不再访问检测器内部共享缓冲，因此无需持有 mtx_，可与 pre 线程并行。
    int n = result.batch_size;
    std::vector<YoloV8BoxVec> boxes;
    auto t_post = std::chrono::steady_clock::now();
    int ret = detector_.post_process(result.nvidia_pparams, result.nvidia_output, boxes,
                                     conf_threshold_, nms_threshold_);
    if (ret != 0) {
        LOG_ERROR("[nvidia] post_process failed");
        return ret;
    }
    auto t_end = std::chrono::steady_clock::now();
    double post_ms = std::chrono::duration<double, std::milli>(t_end - t_post).count();
    g_nvidia_timing.post_ms += post_ms;
    g_nvidia_timing.print_if_due();

    // 每 20 个 batch 打印一次完整单 batch 耗时（pre+forward+post），便于观察波动与平均单帧耗时
    static int batch_log_cnt = 0;
    batch_log_cnt++;
    if (batch_log_cnt % 20 == 1) {
        double pre = g_nvidia_timing.last_pre_ms;
        double fwd = g_nvidia_timing.last_forward_ms;
        double total = pre + fwd + post_ms;
        int b = g_nvidia_timing.last_batch > 0 ? g_nvidia_timing.last_batch : n;
        LOG_DEBUG("[nvidia-batch-per] batch=%d  pre=%.2fms  forward=%.2fms  post=%.2fms  total=%.2fms  avg_per_frame=%.2fms",
                 b, pre, fwd, post_ms, total, total / b);
    }

    // 先按槽位解码检测框
    std::vector<std::vector<DetectorRetData>> slot_dets(n);
    for (int i = 0; i < n && i < (int)boxes.size(); i++) {
        bool from_roi = result.roi_parent_slots[i] >= 0;
        for (auto& box : boxes[i]) {
            DetectorRetData d;
            d.label = box.class_id + 1;
            d.confidence = box.score;
            d.xmin = (int)box.x1;
            d.ymin = (int)box.y1;
            d.xmax = (int)box.x2;
            d.ymax = (int)box.y2;
            d.from_roi = from_roi;
            slot_dets[i].push_back(d);
        }
    }

    // 诊断：ROI 放大槽位检测数量统计（按相机累加，每 50 batch 打印一次）。
    // 判定：det_total≈0 且 empty 占比高 => ROI 放大图零检出（需查 ROI 推理链）；
    //       det_total>0 但无绿色框 => ROI 有检出但全被 nmsMerge 抑制（完整帧已检出同目标，属正常）。
    {
        static std::unordered_map<int, long long> roi_slot_cnt;      // 每相机 ROI 槽位数
        static std::unordered_map<int, long long> roi_empty_cnt;     // 每相机零检出 ROI 槽位数
        static std::unordered_map<int, long long> roi_det_cnt;       // 每相机 ROI 检出框数合计
        static long long roi_batch_cnt = 0;
        for (int i = 0; i < n; i++) {
            if (result.roi_parent_slots[i] >= 0) {
                int cid = result.camera_ids[i];
                roi_slot_cnt[cid]++;
                roi_det_cnt[cid] += (long long)slot_dets[i].size();
                if (slot_dets[i].empty()) roi_empty_cnt[cid]++;
            }
        }
        if (++roi_batch_cnt % 50 == 0) {
            for (auto& kv : roi_slot_cnt) {
                int cid = kv.first;
                long long slots = kv.second;
                long long dets = roi_det_cnt[cid];
                long long empty = roi_empty_cnt[cid];
                LOG_INFO("[roi-detect] cam=%d roi_slots=%lld empty=%lld det_total=%lld avg_per_roi=%.2f",
                         cid, slots, empty, dets, slots ? (double)dets / slots : 0.0);
            }
            roi_slot_cnt.clear();
            roi_empty_cnt.clear();
            roi_det_cnt.clear();
        }
    }

    // 合并：完整帧槽位作为基准，ROI 槽位坐标映射回原图后并入所属相机
    result.detections.assign(n, std::vector<DetectorRetData>());
    // 原图坐标下的最终检测（按相机），用于合并后的 NMS 去重
    std::vector<std::vector<DetectorRetData>> cam_dets(n);

    for (int i = 0; i < n; i++) {
        int parent = result.roi_parent_slots[i];
        if (parent < 0) {
            // 完整帧：检测结果按原图坐标直接作为该相机基准
            result.detections[i] = std::move(slot_dets[i]);
            cam_dets[i] = result.detections[i];
        } else if (parent >= 0 && parent < n) {
            // ROI 槽位：坐标 + 偏移映射回原图，并入父相机（父相机为 batch 槽位索引）
            int ox = result.roi_offset_xs[i];
            int oy = result.roi_offset_ys[i];
            for (auto& d : slot_dets[i]) {
                d.xmin += ox; d.xmax += ox;
                d.ymin += oy; d.ymax += oy;
                cam_dets[parent].push_back(d);
            }
        }
    }

    // 对每个相机做 NMS 去重（主图 + ROI 结果合并后）。
    // roi_enabled_ = 批内任一相机在 camera_roi 启用 ROI（roi_active），
    // 任一相机激活即执行合并；未生成 ROI 槽位的相机 cam_dets 仅含完整帧框，nmsMerge 等效无操作。
    if (roi_enabled_) {
        for (int i = 0; i < n; i++) {
            if (result.roi_parent_slots[i] >= 0) continue;  // 只对完整帧做
            result.detections[i] = nmsMerge(cam_dets[i], nms_iou_threshold_);
        }
    }

    // 诊断：NMS 合并后仍存活的 ROI-only 框（from_roi=true）计数（即最终会被画成绿色的框）。
    // 判定：≈0 => ROI 检出全被完整帧框抑制（绿色框本不该出现，属正常）；
    //       >0  => 本应有绿色框，需查画绿框环节为何未显示。
    {
        static std::unordered_map<int, long long> survive_cnt;   // 每相机存活 ROI-only 框数
        static long long survive_batch_cnt = 0;
        for (int i = 0; i < n; i++) {
            if (result.roi_parent_slots[i] >= 0) continue;       // 只统计完整帧的合并结果
            int cid = result.camera_ids[i];
            long long cnt = 0;
            for (const auto& d : result.detections[i]) {
                if (d.from_roi) cnt++;
            }
            survive_cnt[cid] += cnt;
        }
        if (++survive_batch_cnt % 50 == 0) {
            for (auto& kv : survive_cnt) {
                LOG_INFO("[roi-survive] cam=%d roi_only_survived=%lld", kv.first, kv.second);
            }
            survive_cnt.clear();
        }
    }

    return 0;
}
