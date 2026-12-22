#ifndef ABANDON_ROI_H_
#define ABANDON_ROI_H_

#include <opencv2/core.hpp>
#include <string>
#include <vector>

// 从"车道模板 JSON"自动构建抛洒物差分的路面 ROI 多边形（归一化坐标 0~1）。
//
// 原理（无需每路手画多边形）：
//   系统 TrafficAnalyzer 已根据海量历史车辆轨迹学习出每路相机的车道模板
//   （JSON: <templates_path>/<pole>_<camera_type>_<camera_direction>.json），
//   每车道含 mean_path_x/y（沿行进方向采样的归一化行车路径）。
//   车辆历史行驶过的区域即"路面"，据此自动生成路面多边形，排除天空/树线/路边。
//
// 多车道 -> 多边形边如何确定（min/max 包络）：
//   车道近似平行（沿图像纵向 y 展开）。对每个纵向采样水平线 y：
//   收集所有车道在该 y 处的 x，取 min_x（左边界点）与 max_x（右边界点）。
//   左边界点列（自上而下） + 右边界点列（自下而上）首尾相接，即形成
//   紧贴所有车道外缘的"路面窄带多边形"。
//
// @param json_path  车道模板 JSON 完整路径
// @param x_margin   横向外扩余量（归一化，默认 0.01≈13px@1280 宽），
//                   避免差分框骑在边界上；传 0 表示不加宽。
// @return 归一化多边形顶点；若模板缺失/车道不足/解析失败返回空（调用方回退为全图）。
std::vector<cv::Point2f> buildRoadRoiFromTemplate(const std::string& json_path,
                                                  float x_margin = 0.01f);

#endif  // ABANDON_ROI_H_
