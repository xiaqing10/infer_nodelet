#include "sophon/abandon_roi.h"

#include <jsoncpp/json/json.h>
#include <fstream>
#include <algorithm>
#include <limits>

namespace {

// 一条车道的路径折线（归一化坐标）。
struct LanePath {
    std::vector<float> x;
    std::vector<float> y;
};

// 解析模板 JSON 中某条车道的 mean_path_x/y（SAMPLE_PTS 个点）。
bool readLanePath(const Json::Value& lane, LanePath& out) {
    const Json::Value& px = lane["mean_path_x"];
    const Json::Value& py = lane["mean_path_y"];
    if (!px.isArray() || !py.isArray()) return false;
    if (px.size() != py.size() || px.size() < 2) return false;
    out.x.clear();
    out.y.clear();
    for (Json::ArrayIndex i = 0; i < px.size(); i++) {
        if (!px[i].isNumeric() || !py[i].isNumeric()) return false;
        out.x.push_back(px[i].asFloat());
        out.y.push_back(py[i].asFloat());
    }
    return true;
}

// 在单车道路径折线上，线性插值求 y 处对应的 x。
// 返回 true 且 x 有效；若 y 超出该路径纵向范围则返回 false（该水平线无此车道）。
bool interpXAtY(const LanePath& p, float y, float& x) {
    size_t n = p.y.size();
    for (size_t k = 0; k + 1 < n; k++) {
        float y0 = p.y[k], y1 = p.y[k + 1];
        float lo = std::min(y0, y1), hi = std::max(y0, y1);
        if (y < lo || y > hi) continue;
        float span = y1 - y0;
        float t = (span == 0.0f) ? 0.0f : (y - y0) / span;
        x = p.x[k] + t * (p.x[k + 1] - p.x[k]);
        return true;
    }
    // 恰好落在端点
    if (std::abs(p.y.front() - y) < 1e-6f) { x = p.x.front(); return true; }
    if (std::abs(p.y.back() - y) < 1e-6f) { x = p.x.back(); return true; }
    return false;
}

}  // namespace

std::vector<cv::Point2f> buildRoadRoiFromTemplate(const std::string& json_path,
                                                  float x_margin) {
    std::vector<cv::Point2f> roi;

    std::ifstream ifs(json_path);
    if (!ifs.is_open()) return roi;  // 模板缺失 -> 空（回退全图）

    Json::Value root;
    Json::Reader reader;
    if (!reader.parse(ifs, root)) return roi;

    const Json::Value& lanes = root["lanes"];
    if (!lanes.isArray() || lanes.size() < 1) return roi;

    std::vector<LanePath> paths;
    paths.reserve(lanes.size());
    for (Json::ArrayIndex i = 0; i < lanes.size(); i++) {
        LanePath p;
        if (readLanePath(lanes[i], p)) paths.push_back(std::move(p));
    }
    if (paths.size() < 1) return roi;

    // 全局纵向范围（所有车道的 y 并集）
    float ymin = std::numeric_limits<float>::max();
    float ymax = std::numeric_limits<float>::lowest();
    for (const auto& p : paths) {
        for (float yy : p.y) {
            ymin = std::min(ymin, yy);
            ymax = std::max(ymax, yy);
        }
    }
    if (ymax <= ymin) return roi;

    // 纵向采样水平线（数量取各车道采样点数上限，保证分辨率足够）
    int ny = 40;
    for (const auto& p : paths) ny = std::max(ny, (int)p.y.size());
    if (ny < 3) ny = 3;

    std::vector<cv::Point2f> left, right;
    for (int i = 0; i < ny; i++) {
        float y = ymin + (ymax - ymin) * ((float)i / (ny - 1));
        bool first = true;
        float xmin = 0.0f, xmax = 0.0f;
        for (const auto& p : paths) {
            float x;
            if (!interpXAtY(p, y, x)) continue;
            if (first) {
                xmin = xmax = x;
                first = false;
            } else {
                xmin = std::min(xmin, x);
                xmax = std::max(xmax, x);
            }
        }
        if (first) continue;  // 该水平线上无任何车道（理论上不会发生）
        left.emplace_back(xmin, y);
        right.emplace_back(xmax, y);
    }
    if (left.size() < 2 || right.size() < 2) return roi;

    // 横向外扩余量：仅向道路两侧（左边界向左、右边界向右）扩展，避免差分框骑边
    float m = std::max(0.0f, x_margin);
    for (auto& p : left)  p.x = std::max(0.0f,  p.x - m);
    for (auto& p : right) p.x = std::min(1.0f, p.x + m);

    // 组装闭合多边形：左边界（自下而上，保证纵向单调） + 右边界（自下而上，反向）
    // 约定统一按 y 升序排列两侧点，再拼接。
    std::sort(left.begin(), left.end(),
              [](const cv::Point2f& a, const cv::Point2f& b) { return a.y < b.y; });
    std::sort(right.begin(), right.end(),
              [](const cv::Point2f& a, const cv::Point2f& b) { return a.y < b.y; });

    roi.reserve(left.size() + right.size());
    for (const auto& p : left) roi.push_back(p);           // 左边界 y 升序（下边界）
    for (auto it = right.rbegin(); it != right.rend(); ++it) roi.push_back(*it);  // 右边界 y 降序

    // 至少 3 个不同顶点才视为有效
    if (roi.size() < 3) return std::vector<cv::Point2f>();
    return roi;
}
