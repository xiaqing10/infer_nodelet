#include "sophon/abandon_diff.hpp"
#include "infer.h"
#include "log_macros.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <cstdio>
#include <ctime>
#include <algorithm>

namespace {

inline int clampInt(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

void AbandonDiff::setRoi(const std::vector<cv::Point2f>& poly_norm) {
    roi_norm_.clear();
    for (const auto& p : poly_norm) {
        if (p.x >= 0.0f && p.x <= 1.0f && p.y >= 0.0f && p.y <= 1.0f)
            roi_norm_.push_back(p);
    }
    // 多边形至少需要 3 个有效顶点才启用
    roi_valid_ = (roi_norm_.size() >= 3);
}

// 把归一化 ROI 多边形映射到指定尺寸的掩膜（仅在多边形内部置 255）。
static cv::Mat buildRoiMask(const std::vector<cv::Point2f>& roi_norm, const cv::Size& sz) {
    cv::Mat m = cv::Mat::zeros(sz, CV_8U);
    if (roi_norm.size() < 3) return m;
    std::vector<cv::Point> poly;
    poly.reserve(roi_norm.size());
    for (const auto& p : roi_norm) {
        poly.emplace_back(static_cast<int>(p.x * sz.width),
                          static_cast<int>(p.y * sz.height));
    }
    std::vector<std::vector<cv::Point>> polys{std::move(poly)};
    cv::fillPoly(m, polys, cv::Scalar(255));
    return m;
}

cv::Mat AbandonDiff::alignToRef(const cv::Mat& cur_gray) {
    if (!ref_ready_) return cur_gray.clone();

    // 全局平移估计：以参考帧为模板匹配空间、当前帧为模板，找最佳匹配位置。
    // matchTemplate 属于 opencv_imgproc（不引入 opencv_video，保持跨平台）。
    // 若 cur 相对 ref 有 (+dx,+dy) 平移，则模板放在 (-dx,-dy) 处最佳匹配。
    cv::Mat result;
    cv::matchTemplate(ref_gray_, cur_gray, result, cv::TM_CCOEFF_NORMED);
    double min_val = 0, max_val = 0;
    cv::Point min_loc, max_loc;
    cv::minMaxLoc(result, &min_val, &max_val, &min_loc, &max_loc);

    float dx = static_cast<float>(-max_loc.x);
    float dy = static_cast<float>(-max_loc.y);

    cv::Mat aligned = cur_gray.clone();
    float drift = std::sqrt(dx * dx + dy * dy) / static_cast<float>(std::max(cur_gray.cols, cur_gray.rows));
    if (drift > g_abandon_diff_drift_threshold) {
        // 配准位移过大，视为场景剧变（光照/机位突变），本帧跳过差分
        return aligned;
    }

    cv::Mat M = (cv::Mat_<double>(2, 3) << 1, 0, dx, 0, 1, dy);
    cv::warpAffine(cur_gray, aligned, M, cur_gray.size());
    return aligned;
}

cv::Mat AbandonDiff::computeDiffMask(const cv::Mat& aligned_gray) {
    cv::Mat diff;
    cv::absdiff(aligned_gray, ref_gray_, diff);
    cv::Mat mask;
    cv::threshold(diff, mask, g_abandon_diff_thresh, 255, cv::THRESH_BINARY);

    int e = clampInt(g_abandon_diff_erode, 0, 10);
    int d = clampInt(g_abandon_diff_dilate, 0, 20);
    if (e > 0) {
        cv::Mat ke = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2 * e + 1, 2 * e + 1));
        cv::erode(mask, mask, ke);  // 去噪（孤立小点）
    }
    if (d > 0) {
        cv::Mat kd = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2 * d + 1, 2 * d + 1));
        cv::dilate(mask, mask, kd);  // 连接碎块
    }
    return mask;
}

std::vector<DetectorRetData> AbandonDiff::extractCandidates(
        const cv::Mat& mask,
        const std::vector<DetectorRetData>& main_dets,
        float scale_inv) {
    std::vector<DetectorRetData> out;
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(mask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    for (const auto& c : contours) {
        double area = cv::contourArea(c);
        if (area < 8.0) continue;  // 掩膜坐标下的最小面积，避免噪声框
        cv::Rect r = cv::boundingRect(c);
        if (r.width < 3 || r.height < 3) continue;

        DetectorRetData box;
        box.label = 0;  // 未知抛洒物
        box.confidence = 0.5f;
        box.xmin = (int)(r.x * scale_inv);
        box.ymin = (int)(r.y * scale_inv);
        box.xmax = (int)((r.x + r.width) * scale_inv);
        box.ymax = (int)((r.y + r.height) * scale_inv);

        int w = box.xmax - box.xmin;
        int h = box.ymax - box.ymin;
        int barea = w * h;
        if (barea < g_abandon_diff_area_min || barea > g_abandon_diff_area_max) continue;

        // 与主检测框重叠过大则剔除（可能是车辆/已知目标）
        bool dup = false;
        for (const auto& md : main_dets) {
            if (CalculateOverlap(box.xmin, box.ymin, box.xmax, box.ymax,
                                 md.xmin, md.ymin, md.xmax, md.ymax) > 0.5f) {
                dup = true;
                break;
            }
        }
        if (!dup) out.push_back(box);
    }
    return out;
}

std::vector<DetectorRetData> AbandonDiff::process(
        const cv::Mat& frame,
        const std::vector<DetectorRetData>& main_dets) {
    if (frame.empty()) return {};

    float scale = (g_abandon_diff_scale > 0.05f) ? g_abandon_diff_scale : 0.5f;
    float scale_inv = 1.0f / scale;

    cv::Mat small;
    cv::resize(frame, small, cv::Size(), scale, scale, cv::INTER_AREA);
    if (small.empty()) return {};

    cv::Mat gray;
    if (small.channels() > 1) cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
    else gray = small;

    // CLAHE 光照归一化
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(2.0, cv::Size(8, 8));
    clahe->apply(gray, gray);

    auto now = std::chrono::steady_clock::now();

    // 首帧/参考帧建立
    if (!ref_ready_) {
        ref_gray_ = gray.clone();
        ref_ts_ = now;
        ref_ready_ = true;
        return {};
    }

    // 参考帧定时刷新（应对光照随时间缓慢变化）
    double elapsed_ref = std::chrono::duration<double>(now - ref_ts_).count();
    bool refresh = false;
    if (elapsed_ref >= g_abandon_diff_refresh_sec) refresh = true;

    cv::Mat aligned = alignToRef(gray);

    // 条件刷新：配准正常且前景率很低 -> 画面干净，用当前帧刷新参考帧
    // （前景率仅在 ROI 区域内统计，避免树线/天空晃动干扰刷新判断）
    cv::Mat roi_mask_full;
    if (roi_valid_) roi_mask_full = buildRoiMask(roi_norm_, gray.size());
    if (!refresh) {
        cv::Mat mask_tmp = computeDiffMask(aligned);
        if (roi_valid_) mask_tmp &= roi_mask_full;
        double fg_ratio = cv::countNonZero(mask_tmp) / static_cast<double>(mask_tmp.total());
        if (fg_ratio < g_abandon_diff_refresh_foreground_ratio) refresh = true;
    }

    std::vector<DetectorRetData> confirmed;
    if (refresh) {
        ref_gray_ = gray.clone();
        ref_ts_ = now;
        candidates_.clear();  // 参考帧刷新后旧候选失效
        return confirmed;
    }

    cv::Mat mask = computeDiffMask(aligned);
    if (roi_valid_) mask &= roi_mask_full;  // 仅保留路面区域内的差分
    std::vector<DetectorRetData> raw = extractCandidates(mask, main_dets, scale_inv);

    // ---- 静止确认：与候选池匹配 ----
    float iou_thr = (g_abandon_diff_match_iou > 0.05f) ? g_abandon_diff_match_iou : 0.4f;
    int need_frames = std::max(1, g_abandon_diff_confirm_frames);
    double need_sec = g_abandon_diff_confirm_time_sec;

    std::vector<bool> raw_used(raw.size(), false);

    for (auto& cand : candidates_) {
        int best = -1;
        float best_iou = iou_thr;
        for (size_t i = 0; i < raw.size(); ++i) {
            if (raw_used[i]) continue;
            float iou = CalculateOverlap(cand.box.xmin, cand.box.ymin, cand.box.xmax, cand.box.ymax,
                                         raw[i].xmin, raw[i].ymin, raw[i].xmax, raw[i].ymax);
            if (iou > best_iou) { best_iou = iou; best = (int)i; }
        }
        if (best >= 0) {
            raw_used[best] = true;
            cand.box = raw[best];
            cand.count++;
            cand.last_seen = now;
        } else {
            // 本轮未匹配到：扣减计数，防止短暂遮挡导致误确认
            cand.count = std::max(0, cand.count - 1);
        }
    }

    // 新候选入池
    for (size_t i = 0; i < raw.size(); ++i) {
        if (raw_used[i]) continue;
        Candidate nc;
        nc.box = raw[i];
        nc.count = 1;
        nc.first_seen = now;
        nc.last_seen = now;
        candidates_.push_back(nc);
    }

    // 过期候选清理（超过确认时间的 3 倍未确认则移除，控制内存）
    candidates_.erase(std::remove_if(candidates_.begin(), candidates_.end(),
        [&](const Candidate& c) {
            double age = std::chrono::duration<double>(now - c.last_seen).count();
            return !c.confirmed && age > std::max(need_sec * 3.0, 10.0);
        }), candidates_.end());

    // 确认满足条件的候选
    for (auto& cand : candidates_) {
        if (cand.confirmed) continue;
        double dur = std::chrono::duration<double>(now - cand.first_seen).count();
        if (cand.count >= need_frames && dur >= need_sec) {
            cand.confirmed = true;
            confirmed.push_back(cand.box);
        }
    }

    return confirmed;
}

void AbandonDiff::drawAndSave(const cv::Mat& frame,
                              const std::vector<DetectorRetData>& suspect) {
    if (frame.empty() || suspect.empty()) return;
    cv::Mat vis = frame.clone();
    for (const auto& b : suspect) {
        cv::rectangle(vis, cv::Rect(b.xmin, b.ymin, b.xmax - b.xmin, b.ymax - b.ymin),
                      cv::Scalar(0, 0, 255), 3);
        cv::putText(vis, "ABANDON?", cv::Point(b.xmin, std::max(0, b.ymin - 8)),
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 255), 2);
    }

    try {
        auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        std::tm tm = *std::localtime(&t);
        char name[128];
        std::snprintf(name, sizeof(name), "%s%04d%02d%02d_%02d%02d%02d.jpg",
                      g_abandon_diff_save_path.c_str(),
                      tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                      tm.tm_hour, tm.tm_min, tm.tm_sec);
        cv::imwrite(name, vis);
        LOG_INFO("[abandon_diff] saved %s", name);
    } catch (const std::exception& e) {
        LOG_WARN("[abandon_diff] save failed: %s", e.what());
    }
}
