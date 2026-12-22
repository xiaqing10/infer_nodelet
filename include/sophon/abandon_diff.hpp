#ifndef ABANDON_DIFF_HPP_
#define ABANDON_DIFF_HPP_

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>
#include <chrono>
#include "detector.hpp"

// 抛洒物参考帧差分（Sophon 实验模块）。
//
// 原理：抛洒物本质是"背景原本没有 + 掉落后静止"。维护每路一张"干净路面参考帧"，
// 当前帧经光照归一化(CLAHE)与抗风抖配准(warpAffine)对齐后做 absdiff，
// 找出新出现的静止区域 -> 疑似抛洒物（与类别无关，覆盖未知/罕见类如轮胎/树枝/泡沫）。
//
// 每路相机一个实例（按 camera_id 索引），维护独立参考帧与静止确认候选池。
// 仅使用 opencv_core + opencv_imgproc（不引入 opencv_video，便于跨平台）。
class AbandonDiff {
public:
    AbandonDiff() = default;

    // 处理一帧（原图坐标），返回已确认的疑似抛洒物框（label=0 表示"未知抛洒物"）。
    // main_dets: 同帧主检测框，用于剔除已知车辆/目标（复用 CalculateOverlap）。
    std::vector<DetectorRetData> process(const cv::Mat& frame,
                                         const std::vector<DetectorRetData>& main_dets);

    // 在帧上绘制疑似框并保存图片（原图坐标，用于实验验证/调参）。
    void drawAndSave(const cv::Mat& frame, const std::vector<DetectorRetData>& suspect);

    // 是否已完成参考帧初始化。
    bool ready() const { return ref_ready_; }

    // 设置路面感兴趣区域（多边形，顶点为归一化坐标 0~1，按当前帧宽高映射）。
    // 仅在多边形内部做差分检测，用于排除天空/树线/路边护栏等场景无关区域。
    void setRoi(const std::vector<cv::Point2f>& poly_norm);

private:
    struct Candidate {
        DetectorRetData box;                       // 当前框（原图坐标）
        int count = 0;                             // 出现轮数
        std::chrono::steady_clock::time_point first_seen;
        std::chrono::steady_clock::time_point last_seen;
        bool confirmed = false;
    };

    // ---- 参考帧状态 ----
    cv::Mat ref_gray_;                             // 降采样灰度参考帧
    bool ref_ready_ = false;
    std::chrono::steady_clock::time_point ref_ts_; // 参考帧建立时间（用于定时刷新）

    // ---- 静止确认候选池（跨轮） ----
    std::vector<Candidate> candidates_;

    // 抗风抖配准：将当前灰度帧对齐到参考帧坐标系。
    // 用 cv::matchTemplate（opencv_imgproc，不引入 opencv_video）估计全局平移。
    cv::Mat alignToRef(const cv::Mat& cur_gray);

    // 对齐后差分 -> 二值掩膜（阈值 + 形态学去噪）。
    cv::Mat computeDiffMask(const cv::Mat& aligned_gray);

    // 从掩膜提取候选框（映射回原图坐标 + 面积过滤 + 与主检测框去重）。
    std::vector<DetectorRetData> extractCandidates(const cv::Mat& mask,
                                                   const std::vector<DetectorRetData>& main_dets,
                                                   float scale_inv);

    // ---- 路面感兴趣区域（多边形，归一化坐标） ----
    std::vector<cv::Point2f> roi_norm_;   // 多边形顶点（0~1）
    bool roi_valid_ = false;
};

#endif  // ABANDON_DIFF_HPP_
