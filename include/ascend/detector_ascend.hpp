#ifndef YOLOV8_DET_ASCEND_H
#define YOLOV8_DET_ASCEND_H

#include <iostream>
#include <fstream>
#include <vector>
#include <memory>
#include <mutex>
#include "opencv2/opencv.hpp"
#include "acl/acl.h"
#include "AclLiteUtils.h"
#include "AclLiteModel.h"
#include <chrono>
#include "utils.hpp"

#define DEBUG 0

struct YoloV8Box {
    float x1, y1, x2, y2;
    float score;
    int class_id;
};

using YoloV8BoxVec = std::vector<YoloV8Box>;

// 每帧 letterbox 参数（pre 线程产出，随 InferResult 拷贝给 post 线程，
// 避免共享成员被下一批覆盖——对齐 NVIDIA 的 nvidia_pparams 做法）
struct AscendPreParams {
    std::vector<std::pair<int, int>> txy;      // 每帧 letterbox 平移
    std::vector<std::pair<float, float>> ratios; // 每帧缩放比
    std::vector<int> src_w;                    // 每帧原图宽
    std::vector<int> src_h;                    // 每帧原图高
};

class AclGlobalManager {
private:
    static std::mutex mutex_;
    static bool is_initialized_;
    static int ref_count_;

public:
    static int Init() {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!is_initialized_) {
            aclError ret = aclInit(nullptr);
            if (ret != ACL_SUCCESS) {
                std::cerr << "[ERROR] ACL global init failed, errorcode: " << ret << std::endl;
                return -1;
            }
            std::cout << "[INFO] ACL global init ok" << std::endl;
            is_initialized_ = true;
        }

        ref_count_++;
        return 0;
    }

    static void Release() {
        std::lock_guard<std::mutex> lock(mutex_);

        if (is_initialized_) {
            ref_count_--;
            if (ref_count_ <= 0) {
                aclError ret = aclFinalize();
                if (ret != ACL_SUCCESS) {
                    std::cerr << "[ERROR] ACL global finalize failed, errorcode: " << ret << std::endl;
                } else {
                    std::cout << "[INFO] ACL global finalize ok" << std::endl;
                }
                is_initialized_ = false;
                ref_count_ = 0;
            }
        }
    }

    static bool IsInitialized() { return is_initialized_; }
};

inline std::mutex AclGlobalManager::mutex_;
inline bool AclGlobalManager::is_initialized_ = false;
inline int AclGlobalManager::ref_count_ = 0;

class YoloV8_det {
private:
    std::vector<std::unique_ptr<AclLiteModel>> models_;

    aclrtContext context_ = nullptr;
    aclrtStream stream_ = nullptr;

    aclrtRunMode runMode_;

    void* g_imageDataBuf_ = nullptr;
    uint32_t g_imageDataSize_ = 0;

    std::string modelPath_;
    int32_t modelWidth_ = 640;
    int32_t modelHeight_ = 640;
    float confThreshold_ = 0.35;
    float nmsThreshold_ = 0.45;
    int classNum_ = 10;
    int max_det_ = 300;
    int modelCount_ = 1;

    int srcWidth_;
    int srcHeight_;
    std::vector<InferenceOutput> inferOutputs_;

    // ===== batch 推理支持（动态 batch om）=====
    // 设备端 batch 输入缓冲：N × 640×640×3（NHWC，RGB888，AIPP 静态 1/255）
    void* batchImageBuf_ = nullptr;
    size_t batchImageBufSize_ = 0;
    // 主机端暂存：letterbox 后逐帧打包，一次性 H2D
    std::vector<uint8_t> hostPack_;
    // 每帧 letterbox 参数与原图尺寸（post 阶段按帧还原坐标）
    std::vector<int> batch_src_w_;
    std::vector<int> batch_src_h_;

    // ===== 动态 batch 模型支持 =====
    // om 输入为多输入（含 asc_dynamic_tensor）时为 true；modelMaxBatch_ 由
    // 模型输入总大小 / 单帧大小 推得（如 --dynamic_batch_size=1,2,4,8 → 8）
    bool isDynamicBatch_ = false;
    int modelMaxBatch_ = 1;

    std::vector<std::pair<int, int>> txy_batch;
    std::vector<std::pair<float, float>> ratios_batch;

    int deviceId_ = 0;

    bool is_initialized_ = false;

public:
    explicit YoloV8_det(int deviceId = 0);

    YoloV8_det(const YoloV8_det&) = delete;
    YoloV8_det& operator=(const YoloV8_det&) = delete;
    YoloV8_det(YoloV8_det&& other) noexcept;
    YoloV8_det& operator=(YoloV8_det&& other) noexcept;

    ~YoloV8_det();

    int batch_size = 1;

    int Init(const std::string& model_path, int device_id = -1);

    void setDetectThresholds(float conf, float nms) { confThreshold_ = conf; nmsThreshold_ = nms; }
    // 类别数（含 abandon 等 3 类模型）；仅影响后处理解析通道数（4+n），须与 om 一致
    void setNumClass(int n) { if (n > 0) classNum_ = n; }
    // 模型最大 batch（静态模型=1；动态 batch 模型=om 转换时的最大值，如 8）
    int getModelMaxBatch() const { return modelMaxBatch_; }
    bool isDynamicBatch() const { return isDynamicBatch_; }

    bool IsInitialized() const { return is_initialized_; }
    int GetDeviceId() const { return deviceId_; }
    const std::string& GetModelPath() const { return modelPath_; }

    int Detect(const cv::Mat& image, YoloV8BoxVec& boxes, int index = 0);
    int DetectBatch(const std::vector<cv::Mat>& images,
                    std::vector<YoloV8BoxVec>& boxes_batch, int index = 0);

    // ===== 流水线拆分接口（对齐 NVIDIA：pre 线程做 pre+forward，post 线程做后处理）=====
    // 预处理 + 动态 batch 前向；letterbox 参数写入 pp（随 InferResult 拷贝给 post 线程）
    int PreprocessAndForward(const std::vector<cv::Mat>& images,
                             std::vector<InferenceOutput>& inferOutputs,
                             AscendPreParams& pp, int index = 0);
    // 后处理：从原始输出解析 + NMS + 按 pp 还原到原图坐标
    int PostProcessFrom(const std::vector<InferenceOutput>& inferOutputs,
                        int batch_n, const AscendPreParams& pp,
                        std::vector<YoloV8BoxVec>& boxes_batch);

    void draw_result(cv::Mat& img, YoloV8BoxVec& result);
    void Release();

private:
    int InitInternal(const std::string& model_path);
    void Cleanup();
    int SetCurrentContext();

    int pre_process(const cv::Mat& srcImage);
    int pre_process_batch(const std::vector<cv::Mat>& images);

    int detect(std::vector<InferenceOutput>& inferOutputs, int index);
    // 动态 batch 推理：batch_n 须为 om --dynamic_batch_size 列表中的值之一
    int detect_batch(std::vector<InferenceOutput>& inferOutputs,
                     int batch_n, int index);

    int post_process(const std::vector<InferenceOutput>& inferOutputs,
                     YoloV8BoxVec& boxes);
    int post_process_batch(const std::vector<InferenceOutput>& inferOutputs,
                          std::vector<YoloV8BoxVec>& boxes_batch,
                          int batch_n = 1);

    static float get_aspect_scaled_ratio(int src_w, int src_h, int dst_w, int dst_h, bool* alignWidth);
    void NMS(YoloV8BoxVec& dets, float nmsConfidence);
    void clip_boxes(YoloV8BoxVec& yolobox_vec, int src_w, int src_h);
    int argmax(float* data, int num);
};

#endif
