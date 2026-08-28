#include "traffic_analyzer.h"
#include <fstream>
#include <sstream>
#include <iostream>
#include <dirent.h>
#include <sys/stat.h>
#include <ftw.h>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include <functional>
#include <jsoncpp/json/json.h>

TrafficAnalyzer::TrafficAnalyzer() {}
TrafficAnalyzer::~TrafficAnalyzer() {}

void TrafficAnalyzer::setConfig(const std::string& templates_path,
                                const std::string& events_path,
                                int img_width, int img_height,
                                int stationary_frames,
                                float stationary_threshold) {
    templates_path_ = templates_path;
    events_path_ = events_path;
    img_width_ = img_width;
    img_height_ = img_height;
    stationary_frames_ = stationary_frames;
    stationary_threshold_ = stationary_threshold;
}

Trajectory TrafficAnalyzer::parseTrackFile(const std::string& filepath,
                                           const std::string& camera_type,
                                           const std::string& camera_direction) {
    Trajectory traj;
    traj.camera_type = camera_type;
    traj.camera_direction = camera_direction;

    std::ifstream ifs(filepath);
    if (!ifs.is_open()) return traj;

    std::string line;
    while (std::getline(ifs, line)) {
        if (line.find("id:") == 0) {
            std::stringstream ss(line);
            std::string token;
            while (ss >> token) {
                if (token == "id:") ss >> traj.track_id;
                else if (token == "class:") ss >> traj.class_id;
            }
        } else if (line.find("frame_") == 0) {
            TrackPoint pt;
            // 轨迹行带逗号分隔（如 x: 1040.35, y: 232.661, det_class: 6,...）。
            // 逗号会让 float 读取失败（读取 1040.35 后残留逗号，下个 token 变成 ","，
            // 导致 y 读到 0）。先去掉所有逗号再按空格分词。
            std::string clean;
            clean.reserve(line.size());
            for (char c : line) if (c != ',') clean.push_back(c);
            std::stringstream ss(clean);
            std::string token;
            std::string frame_str;
            ss >> frame_str;
            std::string frame_id_str = frame_str.substr(6, frame_str.size() - 7);
            pt.frame_id = std::stoi(frame_id_str);
            ss >> token; ss >> pt.x;
            ss >> token; ss >> pt.y;
            ss >> token; ss >> pt.class_id;
            pt.x /= img_width_;
            pt.y /= img_height_;
            traj.points.push_back(pt);
        }
    }
    return traj;
}

void TrafficAnalyzer::computeDirection(const std::vector<TrackPoint>& points,
                                       float& dir_x, float& dir_y) {
    dir_x = 0; dir_y = 0;
    if (points.size() < 2) return;
    dir_x = points.back().x - points.front().x;
    dir_y = points.back().y - points.front().y;
    float len = std::sqrt(dir_x * dir_x + dir_y * dir_y);
    if (len > 0) { dir_x /= len; dir_y /= len; }
}

float TrafficAnalyzer::computeSpeed(const std::vector<TrackPoint>& points) {
    if (points.size() < 2) return 0;
    float total_dist = 0;
    for (size_t i = 1; i < points.size(); i++) {
        float dx = points[i].x - points[i-1].x;
        float dy = points[i].y - points[i-1].y;
        total_dist += std::sqrt(dx * dx + dy * dy);
    }
    return total_dist / (points.size() - 1);
}

void TrafficAnalyzer::clusterLanes(std::vector<Trajectory>& trajectories,
                                   std::vector<LaneTemplate>& lanes) {
    if (trajectories.empty()) return;

    const int   MIN_SAMPLES = 100;  // 车道最少需要的轨迹样本数（真实车道通常上千条，剔除边缘/静止杂散簇）
    const float MIN_LANE_W  = 0.03f; // 归一化最小车道宽度（约 57px @ 1920 宽）
    const float GAP_K       = 3.0f;  // 自动聚类 gap 阈值相对中位间距的倍数
    const int   SAMPLE_PTS  = 20;

    // 每条轨迹的特征：mean_x（横向位置）与净行进方向 (dir_x, dir_y)
    std::vector<float> mean_x(trajectories.size(), 0.0f);
    std::vector<float> tdir_x(trajectories.size(), 0.0f), tdir_y(trajectories.size(), 0.0f);
    float sum_ax = 0, sum_ay = 0;
    for (size_t i = 0; i < trajectories.size(); i++) {
        float sum_x = 0;
        for (auto& p : trajectories[i].points) sum_x += p.x;
        mean_x[i] = trajectories[i].points.empty() ? 0.0f : sum_x / trajectories[i].points.size();
        float dx, dy;
        computeDirection(trajectories[i].points, dx, dy);
        tdir_x[i] = dx; tdir_y[i] = dy;
        sum_ax += dx; sum_ay += dy;
    }
    float avg_len = std::sqrt(sum_ax * sum_ax + sum_ay * sum_ay);
    float avg_dir_x = avg_len > 0 ? sum_ax / avg_len : 1.0f;
    float avg_dir_y = avg_len > 0 ? sum_ay / avg_len : 0.0f;

    // 先按行进方向分成"正向/反向"两组（对向车道方向相反，不能混在一起拟合，
    // 否则平均路径会变成半圆、方向互相抵消），再在每组内按 mean_x 的 gap 分道。
    // 这样既区分了对向车道，也在同向内区分多条车道。
    std::vector<int> cluster_ids(trajectories.size(), 0);
    int num_clusters = 0;

    for (int group = 0; group < 2; group++) {
        std::vector<size_t> idx;
        for (size_t i = 0; i < trajectories.size(); i++) {
            float dot = tdir_x[i] * avg_dir_x + tdir_y[i] * avg_dir_y;
            bool fwd = dot >= 0;
            if ((group == 0 && fwd) || (group == 1 && !fwd)) idx.push_back(i);
        }
        if (idx.empty()) continue;

        if (lane_count_ > 0 && group == 0) {
            // 指定车道数：两组各分一半车道，组内按 mean_x 等宽分桶
            float per = lane_count_ / 2.0f;
            int lanes_this = per >= 1 ? (int)std::ceil(per) : 1;
            float lo = mean_x[idx[0]], hi = mean_x[idx[0]];
            for (auto& i : idx) { lo = std::min(lo, mean_x[i]); hi = std::max(hi, mean_x[i]); }
            if (hi <= lo) { lo = 0.0f; hi = 1.0f; }
            float bw = (hi - lo) / lanes_this;
            for (auto& i : idx) {
                int lane = (int)((mean_x[i] - lo) / bw);
                if (lane < 0) lane = 0;
                if (lane >= lanes_this) lane = lanes_this - 1;
                cluster_ids[i] = num_clusters + lane;
            }
            num_clusters += lanes_this;
            continue;
        }

        // 组内按 mean_x 的一维 gap 聚类
        std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return mean_x[a] < mean_x[b]; });
        std::vector<float> gaps;
        for (size_t k = 1; k < idx.size(); k++) gaps.push_back(mean_x[idx[k]] - mean_x[idx[k - 1]]);
        std::vector<float> sorted_gaps = gaps;
        std::sort(sorted_gaps.begin(), sorted_gaps.end());
        float median_gap = sorted_gaps.empty() ? 0.0f : sorted_gaps[sorted_gaps.size() / 2];
        float threshold = std::max(MIN_LANE_W, GAP_K * median_gap);

        int lane = num_clusters;
        cluster_ids[idx[0]] = lane;
        for (size_t k = 1; k < idx.size(); k++) {
            if (mean_x[idx[k]] - mean_x[idx[k - 1]] > threshold) lane++;
            cluster_ids[idx[k]] = lane;
        }
        num_clusters = lane + 1;
    }

    if (num_clusters == 0) num_clusters = 1;

    // 统计每个簇
    std::vector<float> sum_dir_x(num_clusters, 0.0f), sum_dir_y(num_clusters, 0.0f);
    std::vector<std::vector<float>> speeds(num_clusters);
    std::vector<int> count(num_clusters, 0);
    std::vector<float> c_xmin(num_clusters, 1.0f), c_xmax(num_clusters, 0.0f);
    std::vector<std::vector<std::vector<TrackPoint>>> lane_trajs(num_clusters);

    for (size_t i = 0; i < trajectories.size(); i++) {
        int c = cluster_ids[i];
        count[c]++;
        float dx, dy;
        computeDirection(trajectories[i].points, dx, dy);
        sum_dir_x[c] += dx; sum_dir_y[c] += dy;
        speeds[c].push_back(computeSpeed(trajectories[i].points));
        for (auto& p : trajectories[i].points) {
            c_xmin[c] = std::min(c_xmin[c], p.x);
            c_xmax[c] = std::max(c_xmax[c], p.x);
        }
        lane_trajs[c].push_back(trajectories[i].points);
    }

    // 只保留样本充足的车道，剔除空车道/样本过少的簇
    std::vector<int> valid;
    for (int c = 0; c < num_clusters; c++) {
        if (count[c] >= MIN_SAMPLES) valid.push_back(c);
    }
    if (valid.empty()) {
        // 兜底：取样本最多的簇
        int best = 0;
        for (int c = 1; c < num_clusters; c++) if (count[c] > count[best]) best = c;
        valid.push_back(best);
    }

    lanes.clear();
    lanes.reserve(valid.size());
    for (int c : valid) {
        LaneTemplate lane;
        lane.lane_id = (int)lanes.size();  // 按 x 升序重新编号
        lane.sample_count = count[c];

        float dir_len = std::sqrt(sum_dir_x[c] * sum_dir_x[c] + sum_dir_y[c] * sum_dir_y[c]);
        if (dir_len > 0) { lane.direction_x = sum_dir_x[c] / dir_len; lane.direction_y = sum_dir_y[c] / dir_len; }

        if (!speeds[c].empty()) {
            float s = 0;
            for (float v : speeds[c]) s += v;
            lane.mean_speed = s / speeds[c].size();
            float var = 0;
            for (float v : speeds[c]) var += (v - lane.mean_speed) * (v - lane.mean_speed);
            lane.std_speed = std::sqrt(var / speeds[c].size());
        }

        lane.x_min = c_xmin[c];
        lane.x_max = c_xmax[c];

        if (!lane_trajs[c].empty()) {
            lane.mean_path_x.assign(SAMPLE_PTS, 0);
            lane.mean_path_y.assign(SAMPLE_PTS, 0);
            std::vector<int> pc(SAMPLE_PTS, 0);

            for (auto& t : lane_trajs[c]) {
                for (int si = 0; si < SAMPLE_PTS; si++) {
                    float frac = (float)si / (SAMPLE_PTS - 1);
                    float idx_f = frac * (t.size() - 1);
                    int idx = (int)idx_f;
                    float rem = idx_f - idx;
                    if (idx + 1 < (int)t.size()) {
                        lane.mean_path_x[si] += t[idx].x * (1 - rem) + t[idx + 1].x * rem;
                        lane.mean_path_y[si] += t[idx].y * (1 - rem) + t[idx + 1].y * rem;
                    } else {
                        lane.mean_path_x[si] += t[idx].x;
                        lane.mean_path_y[si] += t[idx].y;
                    }
                    pc[si]++;
                }
            }
            for (int si = 0; si < SAMPLE_PTS; si++) {
                if (pc[si] > 0) { lane.mean_path_x[si] /= pc[si]; lane.mean_path_y[si] /= pc[si]; }
            }
        }
        lanes.push_back(lane);
    }
}

void TrafficAnalyzer::learnTemplates(const std::string& tracks_dir,
                                     const std::string& camera_type,
                                     const std::string& camera_direction,
                                     const std::string& pole_name) {
    // Recursively collect all .txt files under tracks_dir
    std::vector<std::string> txt_files;
    std::function<void(const std::string&)> collect_files = [&](const std::string& path) {
        DIR* d = opendir(path.c_str());
        if (!d) return;
        struct dirent* entry;
        while ((entry = readdir(d)) != nullptr) {
            std::string name(entry->d_name);
            if (name == "." || name == "..") continue;
            std::string full = path + "/" + name;
            if (entry->d_type == DT_DIR) {
                collect_files(full);
            } else if (entry->d_type == DT_REG && name.size() > 4 && name.substr(name.size() - 4) == ".txt") {
                // 只保留属于当前相机（pole + direction + type）的轨迹文件
                // （文件名格式：pole_direction_type_time_class_id.txt，见 bytetrack.cpp 保存逻辑）；
                // 跳过事件副本（_wrong_way/_stationary 后缀）。
                std::string marker = pole_name + "_" + camera_direction + "_" + camera_type + "_";
                if (name.find(marker) == std::string::npos) continue;
                if (name.find("_wrong_way.txt") != std::string::npos) continue;
                if (name.find("_stationary.txt") != std::string::npos) continue;
                txt_files.push_back(full);
            }
        }
        closedir(d);
    };
    collect_files(tracks_dir);

    if (txt_files.empty()) {
        std::cerr << "[TrafficAnalyzer] No valid trajectories in " << tracks_dir << std::endl;
        return;
    }

    // 只使用目标类别为 3/4/5/6/7 的轨迹（车辆类），排除静止/非车辆目标，避免污染车道拟合
    const std::vector<int> allow_classes = {3, 4, 5, 6, 7};
    auto is_allowed_class = [&](int cls) {
        for (int c : allow_classes) if (cls == c) return true;
        return false;
    };
    std::vector<Trajectory> trajectories;
    for (auto& filepath : txt_files) {
        Trajectory traj = parseTrackFile(filepath, camera_type, camera_direction);
        traj.pole_name = pole_name;
        if (traj.points.size() >= 10 && is_allowed_class(traj.class_id)) trajectories.push_back(traj);
    }

    if (trajectories.empty()) {
        std::cerr << "[TrafficAnalyzer] No valid trajectories in " << tracks_dir << std::endl;
        return;
    }

    std::cout << "[TrafficAnalyzer] Loaded " << trajectories.size()
              << " trajectories for " << pole_name << "_" << camera_type << "_" << camera_direction << std::endl;

    std::vector<LaneTemplate> lanes;
    clusterLanes(trajectories, lanes);

    std::lock_guard<std::mutex> lock(mtx_);
    bool found = false;
    for (auto& vt : view_templates_) {
        if (vt.pole_name == pole_name &&
            vt.camera_type == camera_type && vt.camera_direction == camera_direction) {
            vt.lanes = lanes; found = true; break;
        }
    }
    if (!found) {
        ViewTemplate vt;
        vt.pole_name = pole_name;
        vt.camera_type = camera_type; vt.camera_direction = camera_direction;
        vt.lanes = lanes;
        view_templates_.push_back(vt);
    }

    std::cout << "[TrafficAnalyzer] Learned " << lanes.size()
              << " lanes for " << pole_name << "_" << camera_type << "_" << camera_direction << std::endl;
}

void TrafficAnalyzer::saveTemplates(const std::string& camera_type,
                                    const std::string& camera_direction,
                                    const std::string& pole_name) {
    std::lock_guard<std::mutex> lock(mtx_);
    for (auto& vt : view_templates_) {
        if (vt.pole_name == pole_name &&
            vt.camera_type == camera_type && vt.camera_direction == camera_direction) {
            Json::Value root;
            root["camera_type"] = camera_type;
            root["camera_direction"] = camera_direction;
            root["pole_name"] = pole_name;
            root["num_lanes"] = (int)vt.lanes.size();

            for (size_t i = 0; i < vt.lanes.size(); i++) {
                Json::Value lane_json;
                lane_json["lane_id"] = vt.lanes[i].lane_id;
                lane_json["sample_count"] = vt.lanes[i].sample_count;
                lane_json["direction_x"] = vt.lanes[i].direction_x;
                lane_json["direction_y"] = vt.lanes[i].direction_y;
                lane_json["mean_speed"] = vt.lanes[i].mean_speed;
                lane_json["std_speed"] = vt.lanes[i].std_speed;
                lane_json["x_min"] = vt.lanes[i].x_min;
                lane_json["x_max"] = vt.lanes[i].x_max;

                Json::Value path_x(Json::arrayValue);
                Json::Value path_y(Json::arrayValue);
                for (auto v : vt.lanes[i].mean_path_x) path_x.append(v);
                for (auto v : vt.lanes[i].mean_path_y) path_y.append(v);
                lane_json["mean_path_x"] = path_x;
                lane_json["mean_path_y"] = path_y;

                root["lanes"].append(lane_json);
            }

            std::string filename = templates_path_ + "/" + pole_name + "_" + camera_type + "_" + camera_direction + ".json";
            std::ofstream ofs(filename);
            if (ofs.is_open()) {
                ofs << root.toStyledString();
                ofs.close();
                std::cout << "[TrafficAnalyzer] Saved templates to " << filename << std::endl;
            }
            break;
        }
    }
}

void TrafficAnalyzer::loadTemplates(const std::string& camera_type,
                                    const std::string& camera_direction,
                                    const std::string& pole_name) {
    std::string filename = templates_path_ + "/" + pole_name + "_" + camera_type + "_" + camera_direction + ".json";
    std::ifstream ifs(filename);
    if (!ifs.is_open()) {
        std::cerr << "[TrafficAnalyzer] No template file: " << filename << std::endl;
        return;
    }

    Json::Value root;
    Json::CharReaderBuilder builder;
    std::string errs;
    if (!Json::parseFromStream(builder, ifs, &root, &errs)) {
        std::cerr << "[TrafficAnalyzer] Failed to parse " << filename << ": " << errs << std::endl;
        return;
    }

    ViewTemplate vt;
    vt.pole_name = pole_name;
    vt.camera_type = root["camera_type"].asString();
    vt.camera_direction = root["camera_direction"].asString();

    Json::Value lanes_json = root["lanes"];
    for (auto& lane_json : lanes_json) {
        LaneTemplate lane;
        lane.lane_id = lane_json["lane_id"].asInt();
        lane.sample_count = lane_json["sample_count"].asInt();
        lane.direction_x = lane_json["direction_x"].asFloat();
        lane.direction_y = lane_json["direction_y"].asFloat();
        lane.mean_speed = lane_json["mean_speed"].asFloat();
        lane.std_speed = lane_json["std_speed"].asFloat();
        lane.x_min = lane_json["x_min"].asFloat();
        lane.x_max = lane_json["x_max"].asFloat();

        for (auto& v : lane_json["mean_path_x"]) lane.mean_path_x.push_back(v.asFloat());
        for (auto& v : lane_json["mean_path_y"]) lane.mean_path_y.push_back(v.asFloat());

        vt.lanes.push_back(lane);
    }

    std::lock_guard<std::mutex> lock(mtx_);
    bool found = false;
    for (auto& existing : view_templates_) {
        if (existing.pole_name == pole_name &&
            existing.camera_type == camera_type && existing.camera_direction == camera_direction) {
            existing = vt; found = true; break;
        }
    }
    if (!found) view_templates_.push_back(vt);

    std::cout << "[TrafficAnalyzer] Loaded " << vt.lanes.size()
              << " lanes from " << filename << std::endl;
}

int TrafficAnalyzer::findBestLane(const std::vector<TrackPoint>& points) {
    std::lock_guard<std::mutex> lock(mtx_);
    for (auto& vt : view_templates_) {
        if (vt.pole_name == camera_pole_ &&
            vt.camera_type == camera_type_ && vt.camera_direction == camera_direction_) {

            float best_score = -1e9;
            int best_lane = -1;
            bool have_same_dir = false;
            for (size_t i = 0; i < vt.lanes.size(); i++) {
                auto& lane = vt.lanes[i];

                // 跳过无效/空车道（样本不足或无数值路径），避免误匹配
                if (lane.sample_count <= 0 || lane.mean_path_x.empty()) continue;

                float dir_x, dir_y;
                computeDirection(points, dir_x, dir_y);
                float dot = dir_x * lane.direction_x + dir_y * lane.direction_y;
                // 该轨迹与车道方向是否一致（对向车道方向相反，dot 为负）
                bool same_dir = dot >= 0.0f;
                float speed = computeSpeed(points);

                float dir_score = dot;
                float speed_score = 1.0f;
                if (lane.std_speed > 0.001f) {
                    float z = std::abs(speed - lane.mean_speed) / lane.std_speed;
                    speed_score = std::exp(-z * z / 2.0f);
                }

                float path_score = 0;
                if (!lane.mean_path_x.empty() && points.size() >= 5) {
                    const int SAMPLE_PTS = 20;
                    float sum_dist = 0;
                    int count = 0;
                    for (int si = 0; si < SAMPLE_PTS; si++) {
                        float frac = (float)si / (SAMPLE_PTS - 1);
                        float idx_f = frac * (points.size() - 1);
                        int idx = (int)idx_f;
                        float rem = idx_f - idx;
                        float px, py;
                        if (idx + 1 < (int)points.size()) {
                            px = points[idx].x * (1 - rem) + points[idx + 1].x * rem;
                            py = points[idx].y * (1 - rem) + points[idx + 1].y * rem;
                        } else {
                            px = points[idx].x; py = points[idx].y;
                        }
                        float dx = px - lane.mean_path_x[si];
                        float dy = py - lane.mean_path_y[si];
                        sum_dist += std::sqrt(dx * dx + dy * dy);
                        count++;
                    }
                    if (count > 0) path_score = -sum_dist / count;
                }

                float score = dir_score * 0.5f + speed_score * 0.2f + path_score * 0.3f;

                // 优先匹配同方向车道（正常行驶车辆只应属于与其同向的车道）；
                // 只有当没有任何同方向车道可匹配时，才退而匹配反向车道
                // （此时 isWrongWay 会依据方向判定为逆行）。
                if (same_dir) {
                    if (!have_same_dir || score > best_score) {
                        have_same_dir = true; best_score = score; best_lane = (int)i;
                    }
                } else {
                    if (!have_same_dir && score > best_score) {
                        best_score = score; best_lane = (int)i;
                    }
                }
            }
            std::cout << "[TrafficAnalyzer] findBestLane: best_lane=" << best_lane << " best_score=" << best_score << std::endl;
            return best_lane;
        }
    }
    std::cout << "[TrafficAnalyzer] findBestLane: no matching view for " << camera_pole_ << "/" << camera_type_ << "/" << camera_direction_
              << " (templates count=" << view_templates_.size() << ")" << std::endl;
    return -1;
}

bool TrafficAnalyzer::isWrongWay(const std::vector<TrackPoint>& points, int lane_id) {
    std::lock_guard<std::mutex> lock(mtx_);
    for (auto& vt : view_templates_) {
        if (vt.pole_name != camera_pole_ ||
            vt.camera_type != camera_type_ || vt.camera_direction != camera_direction_) continue;
        if (lane_id < 0 || lane_id >= (int)vt.lanes.size()) return false;

        float dir_x, dir_y;
        computeDirection(points, dir_x, dir_y);
        float dot = dir_x * vt.lanes[lane_id].direction_x + dir_y * vt.lanes[lane_id].direction_y;
        return dot < -0.3f;
    }
    return false;
}

bool TrafficAnalyzer::isStationary(const std::vector<TrackPoint>& points) {
    if (points.size() < (size_t)stationary_frames_) return false;
    float total_dist = 0;
    size_t start = points.size() - stationary_frames_;
    for (size_t i = start + 1; i < points.size(); i++) {
        float dx = points[i].x - points[i-1].x;
        float dy = points[i].y - points[i-1].y;
        total_dist += std::sqrt(dx * dx + dy * dy);
    }
    return total_dist < stationary_threshold_;
}

TrafficEventType TrafficAnalyzer::analyzeTrajectory(int track_id, int class_id,
                           const std::vector<TrackPoint>& points,
                           const std::string& camera_type,
                           const std::string& camera_direction,
                           const std::string& pole_name,
                           const cv::Mat& frame) {
    if (!enabled_) return TrafficEventType::NONE;
    camera_type_ = camera_type;
    camera_direction_ = camera_direction;
    camera_pole_ = pole_name;

    int lane_id = findBestLane(points);
    if (lane_id < 0) {
        std::cout << "[TrafficAnalyzer] track_id=" << track_id << " class=" << class_id
                  << " camera=" << pole_name << "/" << camera_type << "/" << camera_direction
                  << " points=" << points.size()
                  << " NO LANE MATCHED (templates=" << view_templates_.size() << ")" << std::endl;
        return TrafficEventType::NONE;
    }

    TrafficEvent event;
    event.track_id = track_id;
    event.class_id = class_id;
    event.camera_type = camera_type;
    event.camera_direction = camera_direction;
    event.pole_name = pole_name;
    event.lane_id = lane_id;
    event.timestamp = std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    event.points = points;

    if (isWrongWay(points, lane_id)) {
        event.type = TrafficEventType::WRONG_WAY;
        std::cout << "[TrafficAnalyzer] track_id=" << track_id << " DETECTED: wrong_way lane=" << lane_id << std::endl;
    } else if (isStationary(points)) {
        event.type = TrafficEventType::STATIONARY;
        std::cout << "[TrafficAnalyzer] track_id=" << track_id << " DETECTED: stationary lane=" << lane_id << std::endl;
    } else {
        std::cout << "[TrafficAnalyzer] track_id=" << track_id << " normal (lane=" << lane_id << " no event)" << std::endl;
        return TrafficEventType::NONE;
    }

    saveEvent(event, frame);
    return event.type;
}

void TrafficAnalyzer::saveEvent(const TrafficEvent& event, const cv::Mat& frame) {
    // 每天首次保存事件时清理一次过期事件目录
    auto now_clean = std::chrono::system_clock::now();
    std::time_t now_clean_t = std::chrono::system_clock::to_time_t(now_clean);
    struct tm clean_tm;
    localtime_r(&now_clean_t, &clean_tm);
    if (clean_tm.tm_yday != last_clean_day_) {
        last_clean_day_ = clean_tm.tm_yday;
        cleanOldEvents();
    }

    auto now = std::chrono::system_clock::now();
    auto tt = std::chrono::system_clock::to_time_t(now);
    struct tm tm_buf;
    localtime_r(&tt, &tm_buf);
    std::stringstream ss;
    ss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
    std::string time_str = ss.str();

    std::string event_id_str = event.pole_name + "_" + event.camera_type + "_" + event.camera_direction
        + "_" + time_str + "_id" + std::to_string(event.track_id);
    std::string event_dir = events_path_ + "/" + event_id_str;
    mkdir(event_dir.c_str(), 0755);

    // Save JSON
    Json::Value root;
    root["event_id"] = event_id_str;
    root["track_id"] = event.track_id;
    root["class_id"] = event.class_id;
    root["pole_name"] = event.pole_name;
    root["camera_type"] = event.camera_type;
    root["camera_direction"] = event.camera_direction;
    root["lane_id"] = event.lane_id;
    root["timestamp"] = (Json::Value::Int64)event.timestamp;
    switch (event.type) {
        case TrafficEventType::WRONG_WAY: root["event_type"] = "wrong_way"; break;
        case TrafficEventType::STATIONARY: root["event_type"] = "stationary"; break;

        default: root["event_type"] = "unknown"; break;
    }

    Json::Value pts_json(Json::arrayValue);
    for (auto& p : event.points) {
        Json::Value pt;
        pt["frame"] = p.frame_id;
        pt["x"] = p.x;
        pt["y"] = p.y;
        pt["class"] = p.class_id;
        pts_json.append(pt);
    }
    root["trajectory"] = pts_json;

    std::string json_path = event_dir + "/event.json";
    std::ofstream ofs(json_path);
    if (ofs.is_open()) {
        ofs << root.toStyledString();
        ofs.close();
    }

    // Save JPG with trajectory drawn
    if (!frame.empty()) {
        cv::Mat vis = frame.clone();
        for (size_t i = 1; i < event.points.size(); i++) {
            cv::Point p1(event.points[i-1].x * img_width_, event.points[i-1].y * img_height_);
            cv::Point p2(event.points[i].x * img_width_, event.points[i].y * img_height_);
            cv::Scalar color;
            switch (event.type) {
                case TrafficEventType::WRONG_WAY: color = cv::Scalar(0, 0, 255); break;
                case TrafficEventType::STATIONARY: color = cv::Scalar(0, 255, 255); break;

                default: color = cv::Scalar(0, 255, 0); break;
            }
            cv::line(vis, p1, p2, color, 2);
        }
        std::string img_path = event_dir + "/trajectory.jpg";
        cv::imwrite(img_path, vis);
    }

    std::cout << "[TrafficAnalyzer] Event saved: " << event_id_str
              << " type=" << root["event_type"].asString() << std::endl;
}

void TrafficAnalyzer::cleanOldEvents() {
    if (retention_days_ <= 0) return;
    DIR* dir = opendir(events_path_.c_str());
    if (!dir) return;

    auto now = std::chrono::system_clock::now();
    std::time_t now_t = std::chrono::system_clock::to_time_t(now);
    std::time_t cutoff = now_t - (std::time_t)retention_days_ * 24 * 3600;

    struct dirent* entry;
    while ((entry = readdir(dir)) != nullptr) {
        if (entry->d_type != DT_DIR) continue;
        std::string name(entry->d_name);
        if (name == "." || name == "..") continue;

        // 事件目录名格式: <camera_type>_<camera_direction>_<YYYYMMDD_HHMMSS>_id<trackid>
        // 提取其中的 YYYYMMDD 日期做保留判断
        size_t year_pos = name.find("_20");
        if (year_pos == std::string::npos) continue;
        std::string date_str = name.substr(year_pos + 1, 8);
        if (date_str.size() < 8) continue;

        struct tm tm = {};
        if (strptime(date_str.c_str(), "%Y%m%d", &tm) == nullptr) continue;
        std::time_t dir_t = std::mktime(&tm);
        if (dir_t < cutoff) {
            std::string dir_path = events_path_ + "/" + name;
            std::cout << "[TrafficAnalyzer] Clean old event dir " << dir_path
                      << " (retention_days=" << retention_days_ << ")" << std::endl;
            nftw(dir_path.c_str(), [](const char* fpath, const struct stat*, int, struct FTW*) -> int {
                return remove(fpath);
            }, 64, FTW_DEPTH | FTW_PHYS);
        }
    }
    closedir(dir);
}
