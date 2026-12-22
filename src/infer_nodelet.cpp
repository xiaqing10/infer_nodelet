#include "log_macros.h"
#include <infer.h>
#include <iostream>
#include <string.h>
#include "device_params_config.h"
#include <algorithm>
#include <map>
#include <sys/stat.h>
#include <ctime>
#include <chrono>
#include <thread>
#include <memory>
#include <vector>
#if USE_NVIDIA
#include <cuda_runtime.h>
#endif
// 注册Nodelet
#include <pluginlib/class_list_macros.h>

using namespace std;

namespace infer_ns {
    class DataNodelet : public nodelet::Nodelet {
    public:
        DataNodelet() = default;

    private:
        std::vector<ros::Subscriber> sub_imgs;
        std::vector<ros::Subscriber> sub_radars;
        int next_thread_idx = 0;

        // Helper function to create topic names
        std::string makeTopic(const std::string& prefix,
                             const std::string& pole_name,
                             const std::string& direction,
                             const std::string& focal_type) {
            return "/" + pole_name + "/" + direction + "/" + focal_type + prefix;
        }

        // Unified topic generation
        InferParam createTopicParams(const CameraInfo& cam, const std::string& pole_name) {
            InferParam p;
            p.camera_type = cam.focal_type;
            p.camera_direction = cam.direction;
            p.pole_name = pole_name;
            p.receive_img_topic = makeTopic("_camera/image_raw", pole_name, cam.direction, cam.focal_type);
            p.publish_img_topic = makeTopic("_camera/image_detect", pole_name, cam.direction, cam.focal_type);
            p.publish_img_result = makeTopic("_camera/image_detect_object", pole_name, cam.direction, cam.focal_type);
            p.publish_fps = makeTopic("_camera/image_detect_object/fps_hz", pole_name, cam.direction, cam.focal_type);
            p.receive_radar_topic = makeTopic("/radar/track_object_project", pole_name, cam.direction, "");
            p.shm_name = "/_" + pole_name + "_" + cam.direction + "_" + cam.focal_type + "_camera_image_raw.decoder";
            return p;
        }

        // Load model paths with error handling
        std::vector<std::string> loadModelPaths(ros::NodeHandle& nh) {
            const std::vector<std::string> model_names = {
                "det_engine_name", "color_engine_name",
                "freid_engine_name", "abandon_engine_name"
            };

            std::vector<std::string> paths;
            for (const auto& name : model_names) {
                std::string path;
                if (nh.getParam(name, path)) {
                    paths.push_back(path);
                    LOG_INFO("Loaded model: %s = %s", name.c_str(), path.c_str());
                } else {
                    LOG_INFO("Missing parameter: %s", name.c_str());
                    paths.push_back("");
                }
            }
            return paths;
        }

        // Start inference threads for a single camera
        void startInferenceThread(InferParam param,
                                 const std::vector<std::string>& model_paths,
                                 int dev_id,
                                 int det_class,
                                 int det_stride,
                                 int abandon_class,
                                 int abandon_stride,
                                 int abandon_rate,
                                 const std::string& byte_track_config_file,
                                  bool write_flag,
                                  bool save_img_flag,
                                  const std::string& write_path,
                                  int min_points_len,
                                  int track_retention_days,
                                  bool roi_enabled,
                                 float roi_height_ratio,
                                 float roi_width_ratio,
                                 float roi_y_ratio,
                                 float roi_x_ratio,
                                 float conf_threshold,
                                 float nms_threshold,
                                 int process_delay_print_interval,
                                 bool save_pub_img,
                                 int save_pub_interval,
                                 bool save_det_img,
                                 ros::NodeHandle& nh) {
            auto infer_node = std::make_shared<InferDet>();
            image_transport::ImageTransport it(nh);

            // Setup publishers
            auto pub_img = it.advertise(param.publish_img_topic, 1);
            auto pub_tracker = nh.advertise<infer_nodelet::ImageDetectObject>(
                param.publish_img_result,1
            );
            auto pub_fps = nh.advertise<std_msgs::Float32>(param.publish_fps,1);

            // Configure inference node
            infer_node->loadParam(pub_img, pub_tracker, pub_fps,
                                  param.camera_type, param.camera_direction,
                                  param.pole_name,
                                  abandon_rate,
                                  param.publish_img,
                                  param.draw_tracker);
            infer_node->setWriteParam(byte_track_config_file, write_flag, save_img_flag,
                                     write_path, min_points_len);
            infer_node->setTrackRetentionDays(track_retention_days);
            infer_node->traffic_analyzer.setRetentionDays(track_retention_days);
            infer_node->setSavePubImg(save_pub_img, save_pub_interval);
            infer_node->setSaveDetImg(save_det_img, save_pub_interval);
            infer_node->setRoiParams(roi_enabled, roi_height_ratio, roi_width_ratio,
                                     roi_y_ratio, roi_x_ratio);
            infer_node->setDetectThresholds(conf_threshold, nms_threshold);
            infer_node->setProcessDelayPrintInterval(process_delay_print_interval);
            bool use_shm = false;
            nh.param("use_shm", use_shm, false);
            if (use_shm) {
                infer_node->setShmParam(param.shm_name);
            }

            // Initialize TrafficAnalyzer
            {
                bool ta_enabled = false;
                nh.param("traffic_analyzer/enabled", ta_enabled, false);
                infer_node->traffic_analyzer.setEnabled(ta_enabled);
                // 无论 traffic_analyzer 是否启用，都记录车道模板目录，
                // 供抛洒物"轨迹自动 ROI"读取（其依赖已学习的车道模板 JSON）。
                {
                    std::string tp;
                    nh.param("traffic_analyzer/templates_path", tp, std::string("/data/rvf/nfsroot/templates"));
                    g_templates_path = tp;
                }
                if (ta_enabled) {
                    std::string templates_path, events_path;
                    int stationary_frames = 30;
                    float stationary_threshold = 0.005f;
                    templates_path = g_templates_path;
                    nh.param("traffic_analyzer/events_path", events_path, std::string("/data/rvf/nfsroot/events"));
                    nh.param("traffic_analyzer/stationary_frames", stationary_frames, 30);
                    nh.param("traffic_analyzer/stationary_threshold", stationary_threshold, 0.005f);

                    mkdir(templates_path.c_str(), 0755);
                    mkdir(events_path.c_str(), 0755);

                    infer_node->traffic_analyzer.setConfig(
                        templates_path, events_path, 1920, 1080,
                        stationary_frames, stationary_threshold);
                    // 指定车道数（<=0 表示按轨迹自动聚类）
                    {
                        int lane_count = 0;
                        nh.param("traffic_analyzer/lane_count", lane_count, 0);
                        infer_node->traffic_analyzer.setLaneCount(lane_count);
                    }
                    // Try loading existing templates; if none, learn from yesterday's tracks
                    {
                        std::string template_file = templates_path + "/" + param.pole_name + "_" + param.camera_type + "_" + param.camera_direction + ".json";
                        struct stat st;
                        bool has_templates = (stat(template_file.c_str(), &st) == 0);
                        if (has_templates) {
                            infer_node->traffic_analyzer.loadTemplates(
                                param.camera_type, param.camera_direction, param.pole_name);
                        } else {
                            // Learn from yesterday's tracks
                            auto now = std::chrono::system_clock::now();
                            std::time_t t = std::chrono::system_clock::to_time_t(now);
                            t -= 86400; // yesterday
                            std::stringstream day;
                            day << std::put_time(std::localtime(&t), "%Y-%m-%d");
                            std::string tracks_dir = write_path + day.str() + "/tracks/";
                            LOG_INFO("No templates for %s-%s-%s, learning from %s",
                                     param.pole_name.c_str(), param.camera_type.c_str(), param.camera_direction.c_str(),
                                     tracks_dir.c_str());
                            infer_node->traffic_analyzer.learnTemplates(
                                tracks_dir, param.camera_type, param.camera_direction, param.pole_name);
                            infer_node->traffic_analyzer.saveTemplates(
                                param.camera_type, param.camera_direction, param.pole_name);
                        }
                    }

                    LOG_INFO("TrafficAnalyzer enabled for %s-%s: templates=%s events=%s",
                             param.camera_type.c_str(), param.camera_direction.c_str(),
                             templates_path.c_str(), events_path.c_str());
                }
            }
            //infer_node->loadModel(model_paths);
#if USE_SOPHON || USE_RKNN
            // 使用全局共享 pipeline，不再加载独立模型
            infer_node->setCameraId(next_thread_idx);
#elif USE_NVIDIA
            if (g_nvidia_batch_mode) {
                // batch 模式：使用全局共享 pipeline，不再加载独立模型
                infer_node->setCameraId(next_thread_idx);
            } else {
                infer_node->load_det_model(model_paths[0],dev_id, det_class, det_stride);
            }
#elif USE_ASCEND
            // ASCEND：det 模型加载统一在下方第二段平台分支处理
            // （batch 模式用全局共享 pipeline 不加载；单帧模式每路独立加载；
            //   由下方 if (!g_ascend_batch_mode || video_path) 控制，此处不再加载）
#else
            infer_node->load_det_model(model_paths[0],dev_id, det_class, det_stride);
#endif
#if USE_SOPHON || USE_RKNN
            // Sophon/RKNN 下颜色分类与抛洒物模型为全局共享单实例，在 onInit 中一次性加载，
            // 这里不再为每路加载独立模型。
#elif USE_NVIDIA
            // NVIDIA batch 模式使用全局共享模型；非 batch 模式使用每路独立模型
            if (!g_nvidia_batch_mode) {
                infer_node->load_abandon_model(model_paths[3],dev_id,abandon_class,abandon_stride);
                infer_node->load_color_model(model_paths[1]);
            }
#else
            // ASCEND：batch 模式使用全局共享 pipeline（不加载每路模型）；
            // 单帧模式每路独立模型。视频(test)模式始终使用每路独立模型。
            if (!g_ascend_batch_mode || !param.video_path.empty()) {
                infer_node->load_det_model(model_paths[0],dev_id, det_class, det_stride);
            }
#endif

            // Start processing threads
            int thread_idx = next_thread_idx++;
#if USE_ASCEND
            // ASCEND SHM 模式下 SHM 读取线程与 processResult 线程都通过 camera_id_
            // 索引 g_result_queues，必须在此设置（对齐 Sophon/RKNN/NVIDIA 分支）。
            // 此前未设置导致 camera_id_ 保持默认 -1，vector::operator[](-1) 越界，
            // 多路 SHM 模式下进程直接 SEGV。
            infer_node->setCameraId(thread_idx);
#endif
            // 确保全局队列足够大
            if (thread_idx >= (int)imgQueue.size()) {
                imgQueue.resize(thread_idx + 1);
                trackQueue.resize(thread_idx + 1);
            }
            auto spawn = [](auto func, auto obj, int idx) {
                std::thread(func, obj, idx).detach();
            };

            // Check if video mode
            if (!param.video_path.empty()) {
                LOG_INFO("Starting video file processing thread: %s", param.video_path.c_str());
                std::thread(&InferDet::processVideoFile, infer_node, param.video_path, thread_idx).detach();
            } else {
                spawn(&InferDet::processRadarCamera, infer_node, thread_idx);
            }
            std::thread(&InferDet::processHz, infer_node).detach();
#if USE_SOPHON || USE_RKNN
            std::thread(&InferDet::processResult, infer_node).detach();
            std::thread(&InferDet::publishThread, infer_node).detach();
#elif USE_NVIDIA
            if (g_nvidia_batch_mode) {
                std::thread(&InferDet::processResult, infer_node).detach();
                std::thread(&InferDet::publishThread, infer_node).detach();
            }
#elif USE_ASCEND
            // ASCEND：SHM 单帧模式由 SHM 读取线程推理；batch 模式由全局 pipeline 推理。
            // 两种模式结果都推入 g_result_queues，由本线程消费跟踪+发布。
            // 视频(test)模式走同步路径，不启动。
            if (use_shm || (g_ascend_batch_mode && param.video_path.empty())) {
                std::thread(&InferDet::processResult, infer_node).detach();
                std::thread(&InferDet::publishThread, infer_node).detach();
            }
#endif
#if USE_NVIDIA
            if (!g_nvidia_batch_mode) {
                // 非 batch 模式：颜色/抛洒物为每路实例线程
                std::thread(&InferDet::vehicleColor, infer_node).detach();
                std::thread(&InferDet::abandonDetect, infer_node).detach();
            }
#elif USE_ASCEND
            // ASCEND：抛洒物为全局共享模型（abandon_infer_thread 统一推理），
            // 不启动每路 abandonDetect 线程
#elif USE_RKNN
            // RKNN 颜色/抛洒物为全局共享，不再启动每路线程
#elif !USE_SOPHON
            // 抛洒物检测线程同样受 enable_abandon_detect 开关控制
            if (g_enable_abandon) {
                std::thread(&InferDet::abandonDetect, infer_node).detach();
            }
#endif

            // Create subscribers (only for non-video mode)
            if (param.video_path.empty()) {
                setCamPoleName(thread_idx, param.pole_name);
                sub_radars.emplace_back(nh.subscribe<infer_nodelet::RadarTrackObjectProject>(
                    param.receive_radar_topic, 1,
                    boost::bind(&trackCallback, _1, thread_idx)
                ));
                if (!use_shm)
                    sub_imgs.emplace_back(nh.subscribe<sensor_msgs::Image>(
                        param.receive_img_topic, 1,
                        boost::bind(&imgCallback, _1, thread_idx)
                    ));
            }
        }

        struct CameraVisualConfig {
            std::string direction;
            std::string focal_type;
            bool publish_img = false;
            bool draw_tracker = false;
        };
        std::vector<CameraVisualConfig> camera_visual_config;

        void loadCameraVisualConfig(ros::NodeHandle& nh) {
            XmlRpc::XmlRpcValue vis_list;
            if (!nh.getParam("camera_visual", vis_list)) {
                LOG_INFO("No camera_visual config found, all visualization disabled");
                return;
            }
            if (vis_list.getType() != XmlRpc::XmlRpcValue::TypeArray) {
                LOG_WARN("camera_visual must be a list");
                return;
            }
            for (int i = 0; i < vis_list.size(); i++) {
                CameraVisualConfig cfg;
                if (vis_list[i].hasMember("direction"))
                    cfg.direction = static_cast<std::string>(vis_list[i]["direction"]);
                if (vis_list[i].hasMember("focal_type"))
                    cfg.focal_type = static_cast<std::string>(vis_list[i]["focal_type"]);
                if (vis_list[i].hasMember("publish_img"))
                    cfg.publish_img = static_cast<bool>(vis_list[i]["publish_img"]);
                if (vis_list[i].hasMember("draw_tracker"))
                    cfg.draw_tracker = static_cast<bool>(vis_list[i]["draw_tracker"]);
                camera_visual_config.push_back(cfg);
                LOG_INFO("Camera visual config: %s-%s publish_img=%d draw_tracker=%d",
                         cfg.direction.c_str(), cfg.focal_type.c_str(), cfg.publish_img, cfg.draw_tracker);
            }
        }

        struct CameraFilterConfig {
            std::string pole_name;
            std::string direction;
            std::string focal_type;
            bool enable = true;
        };
        std::vector<CameraFilterConfig> camera_filter_config;

        void loadCameraFilterConfig(ros::NodeHandle& nh) {
            XmlRpc::XmlRpcValue flt_list;
            if (!nh.getParam("camera_filter", flt_list)) {
                LOG_INFO("No camera_filter config found, all cameras enabled");
                return;
            }
            if (flt_list.getType() != XmlRpc::XmlRpcValue::TypeArray) {
                LOG_WARN("camera_filter must be a list");
                return;
            }
            for (int i = 0; i < flt_list.size(); i++) {
                CameraFilterConfig cfg;
                if (flt_list[i].hasMember("pole_name"))
                    cfg.pole_name = static_cast<std::string>(flt_list[i]["pole_name"]);
                if (flt_list[i].hasMember("direction"))
                    cfg.direction = static_cast<std::string>(flt_list[i]["direction"]);
                if (flt_list[i].hasMember("focal_type"))
                    cfg.focal_type = static_cast<std::string>(flt_list[i]["focal_type"]);
                if (flt_list[i].hasMember("enable"))
                    cfg.enable = static_cast<bool>(flt_list[i]["enable"]);
                camera_filter_config.push_back(cfg);
                LOG_INFO("Camera filter config: %s-%s-%s enable=%d",
                         cfg.pole_name.c_str(), cfg.direction.c_str(), cfg.focal_type.c_str(), (int)cfg.enable);
            }
        }

        struct CameraRoiEntry {
            std::string pole_name;
            std::string direction;
            std::string focal_type;
            bool enabled = true;
            float height_ratio = 0.5f;
            float width_ratio = 0.5f;
            float y_ratio = 0.0f;
            float x_ratio = 0.5f;
        };
        std::vector<CameraRoiEntry> camera_roi_config;

        void loadCameraRoiConfig(ros::NodeHandle& nh) {
            XmlRpc::XmlRpcValue roi_list;
            if (!nh.getParam("camera_roi", roi_list)) {
                LOG_INFO("No camera_roi config found, all cameras use global ROI");
                return;
            }
            if (roi_list.getType() != XmlRpc::XmlRpcValue::TypeArray) {
                LOG_WARN("camera_roi must be a list");
                return;
            }
            for (int i = 0; i < roi_list.size(); i++) {
                CameraRoiEntry e;
                if (roi_list[i].hasMember("pole_name"))
                    e.pole_name = static_cast<std::string>(roi_list[i]["pole_name"]);
                if (roi_list[i].hasMember("direction"))
                    e.direction = static_cast<std::string>(roi_list[i]["direction"]);
                if (roi_list[i].hasMember("focal_type"))
                    e.focal_type = static_cast<std::string>(roi_list[i]["focal_type"]);
                if (roi_list[i].hasMember("enabled"))
                    e.enabled = static_cast<bool>(roi_list[i]["enabled"]);
                if (roi_list[i].hasMember("height_ratio"))
                    e.height_ratio = static_cast<double>(roi_list[i]["height_ratio"]);
                if (roi_list[i].hasMember("width_ratio"))
                    e.width_ratio = static_cast<double>(roi_list[i]["width_ratio"]);
                if (roi_list[i].hasMember("y_ratio"))
                    e.y_ratio = static_cast<double>(roi_list[i]["y_ratio"]);
                if (roi_list[i].hasMember("x_ratio"))
                    e.x_ratio = static_cast<double>(roi_list[i]["x_ratio"]);
                camera_roi_config.push_back(e);
                LOG_INFO("Camera ROI config: %s-%s-%s enabled=%d h=%.2f w=%.2f y=%.2f x=%.2f",
                         e.pole_name.c_str(), e.direction.c_str(), e.focal_type.c_str(),
                         (int)e.enabled, e.height_ratio, e.width_ratio, e.y_ratio, e.x_ratio);
            }
        }

        virtual void onInit() override {
            NODELET_INFO("Infer initialized");
            auto private_nh = getMTPrivateNodeHandle();
            auto nh = getMTNodeHandle();

            // Load configuration ----------------------------------------------
            bool test_flag = false;
            private_nh.getParam("test/test_flag", test_flag);

            std::vector<InferParam> infer_params;
            if (!test_flag) {
                DeviceParamsConfig cfg(nh);
                LOG_COUT("MEC Version: " << cfg.meta.version);

                loadCameraVisualConfig(private_nh);
                loadCameraFilterConfig(private_nh);
                loadCameraRoiConfig(private_nh);
                for (const auto& pole : cfg.mec_info.poles) {
                    LOG_INFO("Pole: %s (index:%d)", pole.pole_name.c_str(), pole.pole_index);
                    for (const auto& cam : pole.cameras) {
                        LOG_INFO("  Camera: %s-%s", cam.direction.c_str(), cam.focal_type.c_str());
                        // 按 camera_filter 过滤：enable=false 的相机直接跳过，不创建推理线程/占用 batch 槽位
                        bool filtered_out = false;
                        for (const auto& flt : camera_filter_config) {
                            if (flt.pole_name == pole.pole_name &&
                                flt.direction == cam.direction &&
                                flt.focal_type == cam.focal_type &&
                                !flt.enable) {
                                LOG_INFO("  Camera %s-%s-%s filtered out (disabled)",
                                         pole.pole_name.c_str(), cam.direction.c_str(), cam.focal_type.c_str());
                                filtered_out = true;
                                break;
                            }
                        }
                        if (filtered_out) continue;
                        InferParam p = createTopicParams(cam, pole.pole_name);
                        // Default: no visualization (performance mode)
                        p.publish_img = false;
                        p.draw_tracker = false;
                        // Apply per-camera visualization config
                        for (const auto& vis : camera_visual_config) {
                            if (vis.direction == cam.direction && vis.focal_type == cam.focal_type) {
                                p.publish_img = vis.publish_img;
                                p.draw_tracker = vis.draw_tracker;
                                LOG_INFO("  Visualization enabled for %s-%s: publish_img=%d draw_tracker=%d",
                                         cam.direction.c_str(), cam.focal_type.c_str(), p.publish_img, p.draw_tracker);
                                break;
                            }
                        }
                        infer_params.push_back(p);
                    }
                }
            } else {
                std::string video_path;
                private_nh.getParam("test/video_path", video_path);
                InferParam param;
                private_nh.getParam("test/camera_type", param.camera_type);
                private_nh.getParam("test/camera_direction", param.camera_direction);
                private_nh.getParam("test/publish_img_topic", param.publish_img_topic);
                private_nh.getParam("test/publish_img_result", param.publish_img_result);
                private_nh.getParam("test/publish_fps", param.publish_fps);
                private_nh.getParam("test/publish_img", param.publish_img);
                private_nh.getParam("test/draw_tracker", param.draw_tracker);
                private_nh.getParam("test/receive_radar_topic", param.receive_radar_topic);
                if (!video_path.empty()) {
                    LOG_INFO("RUNNING IN VIDEO FILE MODE: %s", video_path.c_str());
                    param.video_path = video_path;
                } else {
                    LOG_INFO("RUNNING IN TEST MODE (ROS topics)");
                    private_nh.getParam("test/receive_img_topic", param.receive_img_topic);
                }
                private_nh.getParam("test/shm_name", param.shm_name);
                infer_params.push_back(param);
            }
            LOG_INFO("Found %zu camera configurations", infer_params.size());

            // Load models & parameters ------------------------------------------
            auto model_paths = loadModelPaths(private_nh);
            int abandon_rate = 5, min_points_len = 30;
            std::string write_path = "/home/files/nfsroot/", byte_track_config_file = "";
            bool write_flag = false;
            bool save_img_flag = false;

            private_nh.param("abandon_rate", abandon_rate, abandon_rate);
            private_nh.param("min_points_len", min_points_len, min_points_len);
            private_nh.param("write_path", write_path, write_path);
            private_nh.param("byte_track_config_file", byte_track_config_file, byte_track_config_file);

            // 轨迹/交通事件保存天数（默认5天），同时用于轨迹记录清理与 traffic_analyzer 事件清理
            int track_retention_days = 5;
            private_nh.param("track_retention_days", track_retention_days, track_retention_days);
            if (track_retention_days <= 0) track_retention_days = 5;

            // 是否启用抛洒物检测 / 颜色分类（默认关闭；某些项目不需要）
            private_nh.param("enable_abandon_detect", g_enable_abandon, false);
            private_nh.param("enable_color_detect", g_enable_color, false);
#if USE_SOPHON
            // 抛洒物参考帧差分参数（Sophon 实验，检测未知/罕见类抛洒物）
            private_nh.param("abandon_diff_enable", g_abandon_diff_enable, false);
            private_nh.param("abandon_diff_scale", g_abandon_diff_scale, 0.5f);
            private_nh.param("abandon_diff_thresh", g_abandon_diff_thresh, 25);
            private_nh.param("abandon_diff_erode", g_abandon_diff_erode, 1);
            private_nh.param("abandon_diff_dilate", g_abandon_diff_dilate, 3);
            private_nh.param("abandon_diff_match_iou", g_abandon_diff_match_iou, 0.4f);
            private_nh.param("abandon_diff_confirm_frames", g_abandon_diff_confirm_frames, 3);
            private_nh.param("abandon_diff_confirm_time_sec", g_abandon_diff_confirm_time_sec, 3.0f);
            private_nh.param("abandon_diff_drift_threshold", g_abandon_diff_drift_threshold, 0.01f);
            private_nh.param("abandon_diff_refresh_sec", g_abandon_diff_refresh_sec, 300.0f);
            private_nh.param("abandon_diff_refresh_foreground_ratio", g_abandon_diff_refresh_foreground_ratio, 0.02f);
            private_nh.param("abandon_diff_area_min", g_abandon_diff_area_min, 200);
            private_nh.param("abandon_diff_area_max", g_abandon_diff_area_max, 300000);
            private_nh.param("abandon_diff_save_img", g_abandon_diff_save_img, true);
            std::string abandon_diff_save_path;
            private_nh.param("abandon_diff_save_path", abandon_diff_save_path,
                             std::string("/data/rvf/infer_data/abandon_diff/"));
            if (!abandon_diff_save_path.empty()) g_abandon_diff_save_path = abandon_diff_save_path;

            // 抛洒物差分的每路多边形 ROI（按 pole_name+direction+focal_type 匹配相机）。
            // points 为归一化坐标 0~1（相对帧宽高）的多边形顶点，仅在多边形内做差分。
            struct DiffRoiEntry {
                std::string pole, dir, focal;
                bool enabled = false;
                std::vector<std::pair<float, float>> pts;
            };
            std::vector<DiffRoiEntry> diff_roi_cfg;
            XmlRpc::XmlRpcValue diff_roi_list;
            if (private_nh.getParam("abandon_diff_roi", diff_roi_list)) {
                if (diff_roi_list.getType() == XmlRpc::XmlRpcValue::TypeArray) {
                    for (int i = 0; i < diff_roi_list.size(); i++) {
                        DiffRoiEntry e;
                        if (diff_roi_list[i].hasMember("pole_name"))
                            e.pole = static_cast<std::string>(diff_roi_list[i]["pole_name"]);
                        if (diff_roi_list[i].hasMember("direction"))
                            e.dir = static_cast<std::string>(diff_roi_list[i]["direction"]);
                        if (diff_roi_list[i].hasMember("focal_type"))
                            e.focal = static_cast<std::string>(diff_roi_list[i]["focal_type"]);
                        if (diff_roi_list[i].hasMember("enabled"))
                            e.enabled = static_cast<bool>(diff_roi_list[i]["enabled"]);
                        if (diff_roi_list[i].hasMember("points")) {
                            XmlRpc::XmlRpcValue pts = diff_roi_list[i]["points"];
                            if (pts.getType() == XmlRpc::XmlRpcValue::TypeArray) {
                                for (int j = 0; j < pts.size(); j++) {
                                    if (pts[j].getType() == XmlRpc::XmlRpcValue::TypeStruct &&
                                        pts[j].hasMember("x") && pts[j].hasMember("y")) {
                                        float x = static_cast<double>(pts[j]["x"]);
                                        float y = static_cast<double>(pts[j]["y"]);
                                        e.pts.emplace_back(x, y);
                                    }
                                }
                            }
                        }
                        diff_roi_cfg.push_back(e);
                        LOG_INFO("abandon_diff_roi: %s-%s-%s enabled=%d pts=%zu",
                                 e.pole.c_str(), e.dir.c_str(), e.focal.c_str(),
                                 (int)e.enabled, e.pts.size());
                    }
                }
            }
            // 轨迹自动 ROI 全局开关（默认开）：无手动配置时从车道模板自动构建路面多边形
            private_nh.param("abandon_diff_roi_auto", g_abandon_diff_roi_auto, true);
            g_abandon_diff_roi.resize(infer_params.size());
            g_abandon_diff_roi_template_path.resize(infer_params.size());
            for (size_t i = 0; i < infer_params.size(); i++) {
                AbandonDiffRoi rc;
                for (const auto& e : diff_roi_cfg) {
                    if (e.enabled && e.pts.size() >= 3 &&
                        e.pole == infer_params[i].pole_name &&
                        e.dir == infer_params[i].camera_direction &&
                        e.focal == infer_params[i].camera_type) {
                        rc.has_cfg = true;
                        rc.enabled = true;
                        rc.points = e.pts;
                        break;
                    }
                }
                g_abandon_diff_roi[i] = rc;
                if (rc.enabled)
                    LOG_INFO("Camera[%zu] abandon_diff_roi enabled (pts=%zu): %s-%s-%s",
                             i, rc.points.size(), infer_params[i].pole_name.c_str(),
                             infer_params[i].camera_direction.c_str(), infer_params[i].camera_type.c_str());
                // 记录该相机车道模板 JSON 路径（供轨迹自动 ROI；空串=无模板则回退全图）
                g_abandon_diff_roi_template_path[i] =
                    g_templates_path + "/" + infer_params[i].pole_name + "_"
                    + infer_params[i].camera_type + "_"
                    + infer_params[i].camera_direction + ".json";
            }
            LOG_INFO("abandon_diff_roi_auto=%d templates_path=%s",
                     (int)g_abandon_diff_roi_auto, g_templates_path.c_str());
#endif

            private_nh.param("write_flag", write_flag, write_flag);
            private_nh.param("save_img_flag", save_img_flag, save_img_flag);

            // 本地保存发布带框图像（离线调试，默认关），save_pub_interval 秒每相机一帧
            bool save_pub_img = false;
            int save_pub_interval = 5;
            private_nh.param("save_pub_img", save_pub_img, save_pub_img);
            private_nh.param("save_pub_interval", save_pub_interval, save_pub_interval);

            // 本地保存原始检测结果图（跟踪前，验证 ROI 检测有效性，默认关）
            bool save_det_img = false;
            private_nh.param("save_det_img", save_det_img, save_det_img);

            // ROI 完全按相机单独配置（camera_roi），无全局 ROI 开关/比例
            float nms_iou_threshold = 0.5f;
            private_nh.param("nms_iou_threshold", nms_iou_threshold, nms_iou_threshold);

            // 检测置信度阈值与检测器 NMS IoU 阈值（默认 = 各平台检测器硬编码值）
#if USE_NVIDIA
            float conf_threshold = 0.25f;
            float nms_threshold = 0.65f;
#elif USE_SOPHON || USE_RKNN || USE_ASCEND
            float conf_threshold = 0.35f;
            float nms_threshold = 0.45f;
#elif USE_CAMBRICON
            float conf_threshold = 0.25f;
            float nms_threshold = 0.5f;
#else
            float conf_threshold = 0.25f;
            float nms_threshold = 0.45f;
#endif
            private_nh.param("conf_threshold", conf_threshold, conf_threshold);
            private_nh.param("nms_threshold", nms_threshold, nms_threshold);

#if USE_NVIDIA
            // 填充 per-camera ROI 配置表（索引 = camera_id）。ROI 完全按相机单独配置，
            // 未被 camera_roi 显式匹配的相机默认关闭 ROI（enabled=false），无全局 ROI。
            g_camera_roi.resize(infer_params.size());
            bool roi_active = false;
            for (size_t i = 0; i < infer_params.size(); i++) {
                CameraRoiConfig rc;
                rc.enabled = false;              // 未匹配相机默认关闭 ROI
                rc.height_ratio = 0.5f;
                rc.width_ratio = 0.5f;
                rc.y_ratio = 0.0f;
                rc.x_ratio = 0.5f;
                for (const auto& e : camera_roi_config) {
                    if (e.pole_name == infer_params[i].pole_name &&
                        e.direction == infer_params[i].camera_direction &&
                        e.focal_type == infer_params[i].camera_type) {
                        rc.has_cfg = true;
                        rc.enabled = e.enabled;
                        rc.height_ratio = e.height_ratio;
                        rc.width_ratio = e.width_ratio;
                        rc.y_ratio = e.y_ratio;
                        rc.x_ratio = e.x_ratio;
                        break;
                    }
                }
                if (rc.enabled) roi_active = true;
                g_camera_roi[i] = rc;
                LOG_INFO("Camera[%zu] ROI %s-%s-%s: cfg=%d enabled=%d h=%.2f w=%.2f y=%.2f x=%.2f",
                         i, infer_params[i].pole_name.c_str(),
                         infer_params[i].camera_direction.c_str(), infer_params[i].camera_type.c_str(),
                         (int)rc.has_cfg, (int)rc.enabled, rc.height_ratio, rc.width_ratio, rc.y_ratio, rc.x_ratio);
            }
#endif

            int process_delay_print_interval = 10;
            private_nh.param("process_delay_print_interval", process_delay_print_interval, process_delay_print_interval);

            // 批填充目标 max_full：-1 = 未配置，自动取实际启用相机数（infer_params.size()）
            int max_full = -1;
            private_nh.param("max_full", max_full, -1);

            // ROI 调试：保存裁剪的 ROI 图与带 ROI 框的原图（默认关，仅 batch 模式 ROI 启用时生效）
            bool roi_save_debug = false;
            private_nh.param("roi_save_debug", roi_save_debug, false);
            g_roi_save_debug = roi_save_debug;
            g_roi_save_path = write_path + "/roi_debug";

            XmlRpc::XmlRpcValue params;
            private_nh.getParam("model", params);

            // 检测MLU设备数量（通过设备文件，不调用cnrtInit避免与Net::init冲突）
#if USE_CAMBRICON
            int num_devices = 0;
            struct stat st;
            for (int i = 0; i < 8; i++) {
                if (stat(("/dev/cambricon_dev" + std::to_string(i)).c_str(), &st) == 0) {
                    num_devices++;
                } else {
                    break;
                }
            }
            if (num_devices == 0) num_devices = 1;
#elif USE_SOPHON
            int num_devices = 0;
            struct stat st;
            for (int i = 0; i < 8; i++) {
                if (stat(("/dev/bm" + std::to_string(i)).c_str(), &st) == 0) {
                    num_devices++;
                } else {
                    break;
                }
            }
            if (num_devices == 0) num_devices = 1;
#elif USE_ASCEND
            int num_devices = 0;
            struct stat st;
            for (int i = 0; i < 8; i++) {
                if (stat(("/dev/davinci" + std::to_string(i)).c_str(), &st) == 0) {
                    num_devices++;
                } else {
                    break;
                }
            }
            if (num_devices == 0) num_devices = 1;
            // ASCEND batch 模式配置（与 NVIDIA 的 batch_mode 同名键；默认 false=每路单帧并行）
            private_nh.param("batch_mode", g_ascend_batch_mode, false);
            private_nh.param("batch_size", g_ascend_batch_size, 4);
            private_nh.param("pipeline_num", g_ascend_pipeline_num, 1);
            if (g_ascend_pipeline_num < 1) g_ascend_pipeline_num = 1;
            LOG_INFO("ASCEND batch_mode=%d batch_size=%d pipeline_num=%d",
                     (int)g_ascend_batch_mode, g_ascend_batch_size, g_ascend_pipeline_num);
            // 调试日志开关（debug_log: true 时输出统计/耗时类 DEBUG 日志）
            private_nh.param("debug_log", g_debug_log, false);
#elif USE_NVIDIA
            int num_devices = 0;
            cudaError_t cuda_ret = cudaGetDeviceCount(&num_devices);
            if (cuda_ret != cudaSuccess) {
                num_devices = 1;
            }
            if (num_devices == 0) num_devices = 1;
            private_nh.param("batch_mode", g_nvidia_batch_mode, false);
            LOG_INFO("NVIDIA batch_mode=%d", (int)g_nvidia_batch_mode);
            private_nh.param("debug_log", g_debug_log, false);
            LOG_INFO("debug_log=%d", (int)g_debug_log);
#else
            int num_devices = 1;
#endif
            LOG_INFO("Detected %d MLU device(s), distributing %zu cameras round-robin",
                     num_devices, infer_params.size());

#if USE_SOPHON
            // 创建全局共享的 Sophon pipeline
            g_pipeline = std::make_unique<SophonPipeline>();
            g_pipeline->setDetectThresholds(conf_threshold, nms_threshold);
            g_pipeline->init(model_paths[0]);
            int batch_size = g_pipeline->getBatchSize();
            LOG_INFO("Global Sophon pipeline initialized, batch_size=%d conf=%.2f nms=%.2f",
                     batch_size, conf_threshold, nms_threshold);

            // 初始化结果队列（每个相机一个）
            g_result_queues.resize(infer_params.size());
            g_cam_frame_queues.resize(infer_params.size());
#if USE_NVIDIA
            g_frame_cnt_input.assign(infer_params.size(), 0);
            g_frame_cnt_pre.assign(infer_params.size(), 0);
            g_frame_cnt_post.assign(infer_params.size(), 0);
#endif
            g_color_result_queues.resize(infer_params.size());
            g_abandon_result_queues.resize(infer_params.size());

            // 全局共享的颜色分类与抛洒物模型：只加载一次，供所有相机复用（仅在对应开关启用时加载）
            if (g_enable_color) {
                g_color_model = std::make_unique<RESNET>();
                g_color_model->Init(model_paths[1]);
                LOG_INFO("Global color model initialized: %s", model_paths[1].c_str());
            }
            if (g_enable_abandon) {
                g_abandon_model = std::make_unique<Detector>();
                g_abandon_model->init(model_paths[3], 0, 3, 3);
                LOG_INFO("Global abandon model initialized: %s", model_paths[3].c_str());
            }

            // 启动全局三段式流水线线程 + 共享 worker
            int effective_max_full = (max_full > 0) ? max_full : (int)infer_params.size();
            std::thread(batch_preprocess_thread, batch_size, effective_max_full).detach();
            std::thread(batch_postprocess_thread).detach();
            if (g_enable_color) std::thread(color_infer_thread).detach();
            if (g_enable_abandon) std::thread(abandon_infer_thread).detach();
#elif USE_RKNN
            // 创建全局共享的 RKNN pipeline
            std::string det_model_type = "auto";
            if (params.size() > 0 && params[0].hasMember("det_model_type")) {
                det_model_type = std::string(params[0]["det_model_type"]);
            }
            auto rknn_pipeline = std::make_unique<RknnPipeline>();
            rknn_pipeline->setDetectThresholds(conf_threshold, nms_threshold);
            rknn_pipeline->init(model_paths[0], det_model_type);
            g_pipeline = std::move(rknn_pipeline);
            int batch_size = g_pipeline->getBatchSize();
            LOG_INFO("Global RKNN pipeline initialized, batch_size=%d model_type=%s conf=%.2f nms=%.2f",
                     batch_size, det_model_type.c_str(), conf_threshold, nms_threshold);

            // 初始化结果队列（每个相机一个）
            g_result_queues.resize(infer_params.size());
            g_cam_frame_queues.resize(infer_params.size());

            // 启动3个独立推理线程，每个绑定一个NPU核心
            for (int core = 0; core < RKNN_NUM_CORES; core++) {
                std::thread(rknn_infer_thread, core).detach();
            }
            // 结果由 processResult 线程异步消费

            // 全局共享的颜色分类与抛洒物模型：只加载一次，供所有相机复用（仅在对应开关启用时加载）
            g_color_result_queues.resize(infer_params.size());
            g_abandon_result_queues.resize(infer_params.size());
            if (g_enable_color) {
                g_color_model = std::make_unique<GlobalColorModel>();
                g_color_model->Init(model_paths[1]);
                LOG_INFO("Global color model initialized: %s", model_paths[1].c_str());
            }
            if (g_enable_abandon) {
                g_abandon_model = std::make_unique<Detector>();
                g_abandon_model->init(model_paths[3], 0, 3, 3);
                LOG_INFO("Global abandon model initialized: %s", model_paths[3].c_str());
            }
            if (g_enable_color) std::thread(color_infer_thread).detach();
            if (g_enable_abandon) std::thread(abandon_infer_thread).detach();
#elif USE_ASCEND
            // ASCEND 队列无条件按相机数初始化（此前用公有 nh 读 use_shm 判断导致队列
            // size=0 越界崩溃；非 SHM 模式下这些队列不会被使用，提前 resize 无副作用）。
            g_result_queues.resize(infer_params.size());
            LOG_INFO("ASCEND mode: g_result_queues initialized (%zu cameras)", infer_params.size());

            if (g_ascend_batch_mode) {
                // batch 模式：创建全局共享动态 batch pipeline（参照 NVIDIA 方式），
                // 模型须以 atc --dynamic_batch_size 转换，batch_size 须为列表中的值之一。
                // pipeline_num 个实例各自独立模型+context，分摊 AI Core 并行
                g_cam_frame_queues.resize(infer_params.size());
                g_pipelines.resize(g_ascend_pipeline_num);
                for (int p = 0; p < g_ascend_pipeline_num; p++) {
                    auto ascend_pipeline = std::make_unique<AscendPipeline>();
                    ascend_pipeline->setBatchSize(g_ascend_batch_size);
                    ascend_pipeline->setDetectThresholds(conf_threshold, nms_threshold);
                    int ret = ascend_pipeline->init(model_paths[0], 0);
                    if (ret != 0) {
                        LOG_ERROR("Global ASCEND batch pipeline[%d] init failed, ret=%d", p, ret);
                    }
                    g_pipelines[p] = std::move(ascend_pipeline);
                }
                int batch_size = g_ascend_batch_size;
                LOG_INFO("Global ASCEND batch pipeline initialized, instances=%d batch_size=%d conf=%.2f nms=%.2f",
                         g_ascend_pipeline_num, batch_size, conf_threshold, nms_threshold);
                int effective_max_full = (max_full > 0) ? max_full : (int)infer_params.size();
                for (int p = 0; p < g_ascend_pipeline_num; p++) {
                    std::thread(batch_preprocess_thread, batch_size, effective_max_full, p).detach();
                }
                std::thread(batch_postprocess_thread).detach();
            }

            // 全局共享抛洒物模型：单帧/batch 模式均只加载 1 个实例（开关控制）
            g_abandon_result_queues.resize(infer_params.size());
            if (g_enable_abandon) {
                g_abandon_model = std::make_unique<Detector>();
                g_abandon_model->init(model_paths[3], 0, 3, 3);
                LOG_INFO("Global abandon model initialized: %s", model_paths[3].c_str());
                std::thread(abandon_infer_thread).detach();
            }
#elif USE_NVIDIA
            if (g_nvidia_batch_mode) {
                // 创建全局共享的 NVIDIA batch pipeline
                int det_class = 10;
                if (params.size() > 0 && params[0].hasMember("det_class"))
                    det_class = params[0]["det_class"];
                auto nvidia_pipeline = std::make_unique<NvidiaPipeline>();
                nvidia_pipeline->setNumLabels(det_class);
                nvidia_pipeline->setRoiEnabled(roi_active);
                nvidia_pipeline->setNmsIou(nms_iou_threshold);
                nvidia_pipeline->setDetectThresholds(conf_threshold, nms_threshold);
                nvidia_pipeline->init(model_paths[0]);
                g_pipeline = std::move(nvidia_pipeline);
                int batch_size = g_pipeline->getBatchSize();
                LOG_INFO("Global NVIDIA batch pipeline initialized, batch_size=%d det_class=%d roi_active=%d conf=%.2f nms=%.2f nms_iou=%.2f",
                         batch_size, det_class, (int)roi_active, conf_threshold, nms_threshold, nms_iou_threshold);

                // 初始化结果队列（每个相机一个）
                g_result_queues.resize(infer_params.size());
                g_cam_frame_queues.resize(infer_params.size());
#if USE_NVIDIA
                g_frame_cnt_input.assign(infer_params.size(), 0);
                g_frame_cnt_pre.assign(infer_params.size(), 0);
                g_frame_cnt_post.assign(infer_params.size(), 0);
#endif

                // 启动全局三段式流水线线程
                // max_full：未配置(-1)时自动取实际启用相机数；已配置则用配置值（batch_pre 内做安全上限钳制）
                int effective_max_full = (max_full > 0) ? max_full : (int)infer_params.size();
                std::thread(batch_preprocess_thread, batch_size, effective_max_full).detach();
                std::thread(batch_postprocess_thread).detach();

                // NVIDIA batch 模式下，颜色分类与抛洒物为全局共享模型（与 Sophon 一致）
                g_color_result_queues.resize(infer_params.size());
                g_abandon_result_queues.resize(infer_params.size());
                if (g_enable_color) {
                    g_color_model = std::make_unique<GlobalColorModel>();
                    g_color_model->init(model_paths[1]);
                    LOG_INFO("Global color model initialized: %s", model_paths[1].c_str());
                }
                if (g_enable_abandon) {
                    g_abandon_model = std::make_unique<Detector>();
                    g_abandon_model->init(model_paths[3], 0, 3, 3);
                    LOG_INFO("Global abandon model initialized: %s", model_paths[3].c_str());
                }
                if (g_enable_color) std::thread(color_infer_thread).detach();
                if (g_enable_abandon) std::thread(abandon_infer_thread).detach();
            }
#endif

            // Start inference threads -------------------------------------------
            for (size_t infer_index = 0; infer_index < infer_params.size(); infer_index++) {
                int dev_id = infer_index % num_devices;
                int det_class = 10;
                int det_stride = 3;
                int abandon_class = 3;
                int abandon_stride = 3;

                // 如果YAML中model列表有对应的配置项，读取非默认参数
                if (infer_index < static_cast<size_t>(params.size())) {
                    if (params[infer_index].hasMember("det_class"))
                        det_class = params[infer_index]["det_class"];
                    if (params[infer_index].hasMember("det_stride"))
                        det_stride = params[infer_index]["det_stride"];
                    if (params[infer_index].hasMember("abandon_class"))
                        abandon_class = params[infer_index]["abandon_class"];
                    if (params[infer_index].hasMember("abandon_stride"))
                        abandon_stride = params[infer_index]["abandon_stride"];
                }

                LOG_INFO("Camera[%zu] -> MLU device %d (det_class=%d det_stride=%d abandon_class=%d abandon_stride=%d)",
                         infer_index, dev_id, det_class, det_stride, abandon_class, abandon_stride);

                // per-camera ROI：取 g_camera_roi 的 per-camera 配置（未匹配相机默认关），保证画框与 batch 抠图/检测一致
                bool cam_roi_enabled = false;
                float cam_roi_h = 0.5f;
                float cam_roi_w = 0.5f;
                float cam_roi_y = 0.0f;
                float cam_roi_x = 0.5f;
#if USE_NVIDIA
                if (infer_index < g_camera_roi.size()) {
                    const CameraRoiConfig& rc = g_camera_roi[infer_index];
                    cam_roi_enabled = rc.enabled;
                    cam_roi_h = rc.height_ratio;
                    cam_roi_w = rc.width_ratio;
                    cam_roi_y = rc.y_ratio;
                    cam_roi_x = rc.x_ratio;
                }
#endif
                startInferenceThread(infer_params[infer_index], model_paths,dev_id, det_class,det_stride,abandon_class,abandon_stride ,abandon_rate,
                                    byte_track_config_file,
                                    write_flag, save_img_flag, write_path, min_points_len, track_retention_days,
                                    cam_roi_enabled, cam_roi_h, cam_roi_w, cam_roi_y, cam_roi_x, conf_threshold, nms_threshold, process_delay_print_interval, save_pub_img, save_pub_interval, save_det_img, private_nh);
            }
        }
    };
}

PLUGINLIB_EXPORT_CLASS(infer_ns::DataNodelet, nodelet::Nodelet)
