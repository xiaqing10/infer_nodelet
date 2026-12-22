#include "ascend_pipeline.hpp"
#include "detector.hpp"
#include "log_macros.h"
#include <chrono>
#include <algorithm>

int AscendPipeline::init(const std::string& model_path) {
    return init(model_path, 0);
}

int AscendPipeline::init(const std::string& model_path, int device_id) {
    int ret = detector_.Init(model_path, device_id);
    if (ret != 0) {
        LOG_ERROR("[ascend_pipeline] detector init failed, model=%s device=%d",
                  model_path.c_str(), device_id);
        return ret;
    }
    detector_.setDetectThresholds(0.35f, 0.45f);
    // 配置的 batch_size 不得超过模型最大 batch
    if (batch_size_ > detector_.getModelMaxBatch()) {
        LOG_WARN("[ascend_pipeline] batch_size %d > model max batch %d, clamped",
                 batch_size_, detector_.getModelMaxBatch());
        batch_size_ = detector_.getModelMaxBatch();
    }
    return 0;
}

// pre 线程调用：letterbox 打包 + 动态 batch 前向（不做后处理，与 post 线程重叠）
// 动态 batch 只接受 om 转换时 --dynamic_batch_size 列表中的值（如 1,2,4,8），
// 按合法值分块推理（如 5 帧 → 4+1），不满批时不丢帧。
int AscendPipeline::preprocessAndForward(
    std::vector<BatchFrameData>& batch_frames,
    InferResult& result) {
    if (batch_frames.empty()) {
        return 0;
    }

    int total_n = (int)batch_frames.size();

    result.batch_size = total_n;
    result.frames.resize(total_n);
    result.camera_ids.resize(total_n);
    result.img_time_secs.resize(total_n);
    result.img_time_nsecs.resize(total_n);
    result.receive_local_ms_list.resize(total_n);
    result.detections.resize(total_n);
    result.roi_parent_slots.assign(total_n, -1);
    result.roi_offset_xs.assign(total_n, 0);
    result.roi_offset_ys.assign(total_n, 0);
    result.ascend_outputs.clear();
    result.ascend_pparams = AscendPreParams();
    result.ascend_chunk_sizes.clear();

    static const int kAllowed[] = {1, 2, 4, 8, 16, 32, 64};

    size_t idx = 0;
    while (idx < batch_frames.size()) {
        int rem = (int)(batch_frames.size() - idx);
        int want = std::min(rem, batch_size_);
        int n = 1;
        for (int v : kAllowed) {
            if (v <= want) n = v;
        }
        std::vector<cv::Mat> chunk;
        chunk.reserve(n);
        for (int k = 0; k < n; k++) {
            chunk.push_back(batch_frames[idx + k].mat);
        }

        std::vector<InferenceOutput> outs;
        AscendPreParams pp;
        int ret = detector_.PreprocessAndForward(chunk, outs, pp, 0);
        if (ret != 0) {
            LOG_ERROR("[ascend_pipeline] PreprocessAndForward failed, chunk_n=%d", n);
            return ret;
        }

        result.ascend_outputs.push_back(std::move(outs[0]));
        // pp 条目追加到整批 pp（与总帧数对齐）
        result.ascend_pparams.txy.insert(result.ascend_pparams.txy.end(),
                                         pp.txy.begin(), pp.txy.end());
        result.ascend_pparams.ratios.insert(result.ascend_pparams.ratios.end(),
                                            pp.ratios.begin(), pp.ratios.end());
        result.ascend_pparams.src_w.insert(result.ascend_pparams.src_w.end(),
                                           pp.src_w.begin(), pp.src_w.end());
        result.ascend_pparams.src_h.insert(result.ascend_pparams.src_h.end(),
                                           pp.src_h.begin(), pp.src_h.end());
        result.ascend_chunk_sizes.push_back(n);

        idx += n;
    }

    // 帧与元数据移交（浅拷贝 Mat，无深拷贝开销）
    for (int i = 0; i < total_n; i++) {
        result.frames[i] = std::move(batch_frames[i].mat);
        result.camera_ids[i] = batch_frames[i].camera_id;
        result.img_time_secs[i] = batch_frames[i].img_time_sec;
        result.img_time_nsecs[i] = batch_frames[i].img_time_nsec;
        result.receive_local_ms_list[i] = batch_frames[i].receive_local_ms;
    }

    return 0;
}

// post 线程调用：从原始输出解析 + NMS + 坐标还原（与 pre 线程的下一批推理重叠）
int AscendPipeline::postProcess(InferResult& result) {
    auto t0 = std::chrono::steady_clock::now();

    int frame_idx = 0;
    for (size_t c = 0; c < result.ascend_chunk_sizes.size(); c++) {
        int n = result.ascend_chunk_sizes[c];
        if (c >= result.ascend_outputs.size() ||
            frame_idx + n > (int)result.ascend_pparams.txy.size()) {
            LOG_ERROR("[ascend_pipeline] postProcess: chunk metadata mismatch (c=%zu n=%d)", c, n);
            return -1;
        }

        // 切出本 chunk 的 pp
        AscendPreParams pp;
        pp.txy.assign(result.ascend_pparams.txy.begin() + frame_idx,
                      result.ascend_pparams.txy.begin() + frame_idx + n);
        pp.ratios.assign(result.ascend_pparams.ratios.begin() + frame_idx,
                         result.ascend_pparams.ratios.begin() + frame_idx + n);
        pp.src_w.assign(result.ascend_pparams.src_w.begin() + frame_idx,
                        result.ascend_pparams.src_w.begin() + frame_idx + n);
        pp.src_h.assign(result.ascend_pparams.src_h.begin() + frame_idx,
                        result.ascend_pparams.src_h.begin() + frame_idx + n);

        std::vector<InferenceOutput> outs;
        outs.push_back(result.ascend_outputs[c]);

        std::vector<YoloV8BoxVec> boxes;
        int ret = detector_.PostProcessFrom(outs, n, pp, boxes);
        if (ret != 0) {
            LOG_ERROR("[ascend_pipeline] PostProcessFrom failed, chunk_n=%d", n);
            return ret;
        }

        for (int k = 0; k < n; k++) {
            int i = frame_idx + k;
            const cv::Mat& src = result.frames[i];
            for (const auto& box : boxes[k]) {
                DetectorRetData d;
                d.label = box.class_id + 1;
                d.confidence = box.score;
                d.xmin = (int)box.x1;
                d.ymin = (int)box.y1;
                d.xmax = (int)box.x2;
                d.ymax = (int)box.y2;
                if (d.xmin < 0 || d.ymin < 0 || d.xmax > src.cols || d.ymax > src.rows) continue;
                result.detections[i].push_back(d);
            }
        }
        frame_idx += n;
    }

    auto t1 = std::chrono::steady_clock::now();
    LOG_DEBUG("[ascend_pipeline] post=%.1fms batch_n=%d",
              std::chrono::duration<double, std::milli>(t1 - t0).count(),
              result.batch_size);
    return 0;
}
