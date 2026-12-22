#include "detector_ascend.hpp"
#include "log_macros.h"
#include <string>
#include <vector>
#include <thread>
#include <cmath>
#include <algorithm>
#include <memory>

using namespace std;

const std::vector<std::vector<int>> colors = {
    {255, 0, 0}, {255, 85, 0}, {255, 170, 0}, {255, 255, 0},
    {170, 255, 0}, {85, 255, 0}, {0, 255, 0}, {0, 255, 85},
    {0, 255, 170}, {0, 255, 255}, {0, 170, 255}, {0, 85, 255},
    {0, 0, 255}, {85, 0, 255}, {170, 0, 255}, {255, 0, 255},
    {255, 0, 170}, {255, 0, 85}, {255, 0, 0}, {255, 0, 255},
    {255, 85, 255}, {255, 170, 255}, {255, 255, 255}, {170, 255, 255},
    {85, 255, 255}};

const std::vector<std::string> coco_labels = {
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
    "toothbrush"
};

#define RGBU8_IMAGE_SIZE(width, height) ((width) * (height) * 3)

YoloV8_det::YoloV8_det(int deviceId) : deviceId_(deviceId) {
    std::cout << "[INFO] YoloV8_det constructor, deviceId: " << deviceId_ << std::endl;
}

YoloV8_det::YoloV8_det(YoloV8_det&& other) noexcept
    : models_(std::move(other.models_)),
      context_(other.context_),
      stream_(other.stream_),
      runMode_(other.runMode_),
      g_imageDataBuf_(other.g_imageDataBuf_),
      g_imageDataSize_(other.g_imageDataSize_),
      modelPath_(std::move(other.modelPath_)),
      modelWidth_(other.modelWidth_),
      modelHeight_(other.modelHeight_),
      confThreshold_(other.confThreshold_),
      nmsThreshold_(other.nmsThreshold_),
      classNum_(other.classNum_),
      max_det_(other.max_det_),
      modelCount_(other.modelCount_),
      srcWidth_(other.srcWidth_),
      srcHeight_(other.srcHeight_),
      inferOutputs_(std::move(other.inferOutputs_)),
      txy_batch(std::move(other.txy_batch)),
      ratios_batch(std::move(other.ratios_batch)),
      deviceId_(other.deviceId_),
      is_initialized_(other.is_initialized_) {
    other.context_ = nullptr;
    other.stream_ = nullptr;
    other.runMode_ = ACL_HOST;
    other.g_imageDataBuf_ = nullptr;
    other.g_imageDataSize_ = 0;
    other.is_initialized_ = false;
}

YoloV8_det& YoloV8_det::operator=(YoloV8_det&& other) noexcept {
    if (this != &other) {
        Cleanup();

        models_ = std::move(other.models_);
        context_ = other.context_;
        stream_ = other.stream_;
        runMode_ = other.runMode_;
        g_imageDataBuf_ = other.g_imageDataBuf_;
        g_imageDataSize_ = other.g_imageDataSize_;
        modelPath_ = std::move(other.modelPath_);
        modelWidth_ = other.modelWidth_;
        modelHeight_ = other.modelHeight_;
        confThreshold_ = other.confThreshold_;
        nmsThreshold_ = other.nmsThreshold_;
        classNum_ = other.classNum_;
        max_det_ = other.max_det_;
        modelCount_ = other.modelCount_;
        srcWidth_ = other.srcWidth_;
        srcHeight_ = other.srcHeight_;
        inferOutputs_ = std::move(other.inferOutputs_);
        txy_batch = std::move(other.txy_batch);
        ratios_batch = std::move(other.ratios_batch);
        deviceId_ = other.deviceId_;
        is_initialized_ = other.is_initialized_;

        other.context_ = nullptr;
        other.stream_ = nullptr;
        other.runMode_ = ACL_HOST;
        other.g_imageDataBuf_ = nullptr;
        other.g_imageDataSize_ = 0;
        other.is_initialized_ = false;
    }
    return *this;
}

YoloV8_det::~YoloV8_det() {
    Cleanup();
    std::cout << "[INFO] YoloV8_det destructor, deviceId: " << deviceId_ << std::endl;
}

void YoloV8_det::Cleanup() {
    if (is_initialized_) {
        if (!models_.empty()) {
            for (auto& model : models_) {
                if (model) {
                    model->DestroyResource();
                }
            }
            models_.clear();
        }

        if (g_imageDataBuf_ != nullptr) {
            aclrtFree(g_imageDataBuf_);
            g_imageDataBuf_ = nullptr;
            g_imageDataSize_ = 0;
            std::cout << "[INFO] Input buffer freed for device " << deviceId_ << std::endl;
        }

        if (batchImageBuf_ != nullptr) {
            aclrtFree(batchImageBuf_);
            batchImageBuf_ = nullptr;
            batchImageBufSize_ = 0;
            std::cout << "[INFO] Batch input buffer freed for device " << deviceId_ << std::endl;
        }

        if (stream_ != nullptr) {
            aclrtDestroyStream(stream_);
            stream_ = nullptr;
            std::cout << "[INFO] Stream destroyed for device " << deviceId_ << std::endl;
        }

        if (context_ != nullptr) {
            aclrtDestroyContext(context_);
            context_ = nullptr;
            std::cout << "[INFO] Context destroyed for device " << deviceId_ << std::endl;
        }

        aclrtResetDevice(deviceId_);
        std::cout << "[INFO] Device " << deviceId_ << " reset" << std::endl;

        AclGlobalManager::Release();

        is_initialized_ = false;
        std::cout << "[INFO] Detector cleaned up for device " << deviceId_ << std::endl;
    }
}

int YoloV8_det::SetCurrentContext() {
    if (context_ == nullptr) {
        std::cerr << "[ERROR] Context is null for device " << deviceId_ << std::endl;
        return -1;
    }

    aclError ret = aclrtSetCurrentContext(context_);
    if (ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Set current context failed for device " << deviceId_
                  << ", error: " << ret << std::endl;
        return -1;
    }

    return 0;
}

int YoloV8_det::Init(const std::string& model_path, int device_id) {
    if (device_id >= 0) {
        deviceId_ = device_id;
    }

    return InitInternal(model_path);
}

int YoloV8_det::InitInternal(const std::string& model_path) {
    if (is_initialized_) {
        std::cout << "[WARN] Detector already initialized for device " << deviceId_ << std::endl;
        return 0;
    }

    modelPath_ = model_path;

    std::cout << "\n=== YoloV8_det::Init Start ===" << std::endl;
    std::cout << "Device ID: " << deviceId_ << std::endl;
    std::cout << "Model path: " << modelPath_ << std::endl;

    int ret = AclGlobalManager::Init();
    if (ret != 0) {
        std::cerr << "[ERROR] ACL global initialization failed" << std::endl;
        return -1;
    }

    aclError acl_ret = aclrtSetDevice(deviceId_);
    if (acl_ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Set device " << deviceId_ << " failed, error: " << acl_ret << std::endl;
        AclGlobalManager::Release();
        return -1;
    }
    std::cout << "[INFO] Open device " << deviceId_ << " ok" << std::endl;

    acl_ret = aclrtCreateContext(&context_, deviceId_);
    if (acl_ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Create context failed for device " << deviceId_
                  << ", error: " << acl_ret << std::endl;
        aclrtResetDevice(deviceId_);
        AclGlobalManager::Release();
        return -1;
    }
    std::cout << "[INFO] Create context ok for device " << deviceId_ << std::endl;

    acl_ret = aclrtSetCurrentContext(context_);
    if (acl_ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Set current context failed for device " << deviceId_
                  << ", error: " << acl_ret << std::endl;
        aclrtDestroyContext(context_);
        context_ = nullptr;
        aclrtResetDevice(deviceId_);
        AclGlobalManager::Release();
        return -1;
    }

    acl_ret = aclrtCreateStream(&stream_);
    if (acl_ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Create stream failed for device " << deviceId_
                  << ", error: " << acl_ret << std::endl;
        aclrtDestroyContext(context_);
        context_ = nullptr;
        aclrtResetDevice(deviceId_);
        AclGlobalManager::Release();
        return -1;
    }
    std::cout << "[INFO] Create stream ok for device " << deviceId_ << std::endl;

    acl_ret = aclrtGetRunMode(&runMode_);
    if (acl_ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Get runMode failed for device " << deviceId_
                  << ", error: " << acl_ret << std::endl;
        aclrtDestroyStream(stream_);
        stream_ = nullptr;
        aclrtDestroyContext(context_);
        context_ = nullptr;
        aclrtResetDevice(deviceId_);
        AclGlobalManager::Release();
        return -1;
    }

    std::cout << "Running in " << (runMode_ == ACL_HOST ? "HOST" : "DEVICE")
              << " mode on device " << deviceId_ << std::endl;

    g_imageDataSize_ = RGBU8_IMAGE_SIZE(modelWidth_, modelHeight_);
    acl_ret = aclrtMalloc(&g_imageDataBuf_, g_imageDataSize_, ACL_MEM_MALLOC_HUGE_FIRST);
    if (acl_ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Malloc device input buffer failed on device " << deviceId_
                  << ", error: " << acl_ret << std::endl;
        aclrtDestroyStream(stream_);
        stream_ = nullptr;
        aclrtDestroyContext(context_);
        context_ = nullptr;
        aclrtResetDevice(deviceId_);
        AclGlobalManager::Release();
        return -1;
    }
    std::cout << "[INFO] Allocated device input buffer: " << g_imageDataSize_ << " bytes" << std::endl;

    models_.clear();
    for (int i = 0; i < modelCount_; i++) {
        auto model = std::make_unique<AclLiteModel>();

        AclLiteError model_ret = model->Init(modelPath_.c_str());
        if (model_ret != ACL_SUCCESS) {
            std::cerr << "[ERROR] Model " << i << " init failed on device " << deviceId_
                      << ", error: " << model_ret << std::endl;
            for (auto& m : models_) {
                m->DestroyResource();
            }
            models_.clear();

            aclrtFree(g_imageDataBuf_);
            g_imageDataBuf_ = nullptr;
            aclrtDestroyStream(stream_);
            stream_ = nullptr;
            aclrtDestroyContext(context_);
            context_ = nullptr;
            aclrtResetDevice(deviceId_);
            AclGlobalManager::Release();
            return -1;
        }

        model_ret = model->CreateInput(g_imageDataBuf_, g_imageDataSize_);
        if (model_ret != ACL_SUCCESS) {
            std::cerr << "[ERROR] Model " << i << " CreateInput failed on device " << deviceId_
                      << ", error: " << model_ret << std::endl;
            for (auto& m : models_) {
                m->DestroyResource();
            }
            models_.clear();

            aclrtFree(g_imageDataBuf_);
            g_imageDataBuf_ = nullptr;
            aclrtDestroyStream(stream_);
            stream_ = nullptr;
            aclrtDestroyContext(context_);
            context_ = nullptr;
            aclrtResetDevice(deviceId_);
            AclGlobalManager::Release();
            return -1;
        }

        models_.push_back(std::move(model));
        std::cout << "Model " << i << " loaded successfully on device " << deviceId_ << std::endl;

        // 探测动态 batch 模型：输入总大小 = max_batch × 单帧大小
        if (g_imageDataSize_ > 0) {
            size_t modelInputSize = models_[0]->GetModelInputSize(0);
            modelMaxBatch_ = (int)(modelInputSize / g_imageDataSize_);
            if (modelMaxBatch_ < 1) modelMaxBatch_ = 1;
            isDynamicBatch_ = (modelMaxBatch_ > 1);
            if (i == 0) {
                std::cout << "Model input size: " << modelInputSize
                          << " bytes, max batch: " << modelMaxBatch_
                          << (isDynamicBatch_ ? " (dynamic batch)" : " (static batch)")
                          << std::endl;
            }
        }
    }

    is_initialized_ = true;

    std::cout << "YOLOv8 model initialized successfully on device " << deviceId_ << "!" << std::endl;
    std::cout << "Model size: " << modelWidth_ << "x" << modelHeight_ << std::endl;
    std::cout << "Model count: " << modelCount_ << std::endl;
    std::cout << "Confidence threshold: " << confThreshold_ << std::endl;
    std::cout << "NMS threshold: " << nmsThreshold_ << std::endl;
    std::cout << "Class number: " << classNum_ << std::endl;
    std::cout << "=== YoloV8_det::Init Complete ===\n" << std::endl;

    return 0;
}

float YoloV8_det::get_aspect_scaled_ratio(int src_w, int src_h, int dst_w, int dst_h, bool* pIsAligWidth) {
    float ratio;
    float r_w = (float)dst_w / src_w;
    float r_h = (float)dst_h / src_h;
    if (r_h > r_w) {
        *pIsAligWidth = true;
        ratio = r_w;
    } else {
        *pIsAligWidth = false;
        ratio = r_h;
    }
    return ratio;
}

int YoloV8_det::pre_process(const cv::Mat& srcImage) {
    if (!is_initialized_) {
        std::cerr << "[ERROR] Detector not initialized" << std::endl;
        return -1;
    }

    if (srcImage.empty()) {
        std::cerr << "[ERROR] Source image is empty" << std::endl;
        return -1;
    }

    if (SetCurrentContext() != 0) {
        return -1;
    }

    srcWidth_ = srcImage.cols;
    srcHeight_ = srcImage.rows;

    txy_batch.clear();
    ratios_batch.clear();

    bool isAlignWidth = false;
    float ratio = get_aspect_scaled_ratio(srcWidth_, srcHeight_, modelWidth_, modelHeight_, &isAlignWidth);

    int tx1 = 0, ty1 = 0;
    if (isAlignWidth) {
        int resized_h = srcHeight_ * ratio;
        ty1 = (modelHeight_ - resized_h) / 2;
    } else {
        int resized_w = srcWidth_ * ratio;
        tx1 = (modelWidth_ - resized_w) / 2;
    }

    txy_batch.push_back(std::make_pair(tx1, ty1));
    ratios_batch.push_back(std::make_pair(ratio, ratio));

    cv::Mat rgbImage;
    cv::cvtColor(srcImage, rgbImage, cv::COLOR_BGR2RGB);

    int resized_w, resized_h;
    if (isAlignWidth) {
        resized_w = modelWidth_;
        resized_h = (int)(srcHeight_ * ratio);
    } else {
        resized_w = (int)(srcWidth_ * ratio);
        resized_h = modelHeight_;
    }

    cv::Mat resizedImage;
    cv::resize(rgbImage, resizedImage, cv::Size(resized_w, resized_h));

    cv::Mat canvas(modelHeight_, modelWidth_, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::Mat roi = canvas(cv::Rect(tx1, ty1, resized_w, resized_h));
    resizedImage.copyTo(roi);

    aclrtMemcpyKind policy = (runMode_ == ACL_HOST) ?
                             ACL_MEMCPY_HOST_TO_DEVICE : ACL_MEMCPY_DEVICE_TO_DEVICE;
    aclError ret = aclrtMemcpy(g_imageDataBuf_, g_imageDataSize_,
                               canvas.ptr<uint8_t>(), g_imageDataSize_, policy);
    if (ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Copy resized image data to device failed on device " << deviceId_
                  << ", error: " << ret << std::endl;
        return -1;
    }

    return 0;
}

int YoloV8_det::pre_process_batch(const std::vector<cv::Mat>& images) {
    if (!is_initialized_) {
        std::cerr << "[ERROR] Detector not initialized" << std::endl;
        return -1;
    }

    if (images.empty()) {
        std::cerr << "[ERROR] No images provided" << std::endl;
        return -1;
    }

    if (SetCurrentContext() != 0) {
        return -1;
    }

    txy_batch.clear();
    ratios_batch.clear();
    batch_src_w_.clear();
    batch_src_h_.clear();

    const size_t frame_bytes = (size_t)modelWidth_ * modelHeight_ * 3;
    // 动态 batch 模型：缓冲按 max batch 分配、Execute 按 max batch 大小传入
    // （消除 "Input size verify failed" 警告，实际帧数由 SetDynamicBatchSize 声明）；
    // 静态模型按实际帧数分配。
    const size_t alloc_frames = isDynamicBatch_ ? (size_t)modelMaxBatch_ : images.size();
    const size_t need = frame_bytes * alloc_frames;

    // 设备端缓冲按需分配（首次或帧数变大时重新分配）
    if (batchImageBufSize_ < need) {
        if (batchImageBuf_ != nullptr) {
            aclrtFree(batchImageBuf_);
            batchImageBuf_ = nullptr;
            batchImageBufSize_ = 0;
        }
        aclError ret = aclrtMalloc(&batchImageBuf_, need, ACL_MEM_MALLOC_HUGE_FIRST);
        if (ret != ACL_SUCCESS) {
            std::cerr << "[ERROR] Malloc batch device buffer (" << need
                      << " bytes) failed on device " << deviceId_
                      << ", error: " << ret << std::endl;
            return -1;
        }
        batchImageBufSize_ = need;
    }

    if (hostPack_.size() < need) {
        hostPack_.resize(need);
    }

    // 逐帧 letterbox（与单帧 pre_process 完全一致：BGR→RGB、等比缩放、114 灰边）
    // 静态 AIPP 输入为 RGB888_U8 NHWC 连续排布：[N, 640, 640, 3]
    for (size_t i = 0; i < images.size(); i++) {
        const cv::Mat& srcImage = images[i];
        if (srcImage.empty()) {
            std::cerr << "[ERROR] Batch image[" << i << "] is empty" << std::endl;
            return -1;
        }

        bool isAlignWidth = false;
        float ratio = get_aspect_scaled_ratio(srcImage.cols, srcImage.rows,
                                              modelWidth_, modelHeight_, &isAlignWidth);

        int tx1 = 0, ty1 = 0;
        if (isAlignWidth) {
            int resized_h = (int)(srcImage.rows * ratio);
            ty1 = (modelHeight_ - resized_h) / 2;
        } else {
            int resized_w = (int)(srcImage.cols * ratio);
            tx1 = (modelWidth_ - resized_w) / 2;
        }

        txy_batch.push_back(std::make_pair(tx1, ty1));
        ratios_batch.push_back(std::make_pair(ratio, ratio));
        batch_src_w_.push_back(srcImage.cols);
        batch_src_h_.push_back(srcImage.rows);

        cv::Mat rgbImage;
        cv::cvtColor(srcImage, rgbImage, cv::COLOR_BGR2RGB);

        int resized_w, resized_h;
        if (isAlignWidth) {
            resized_w = modelWidth_;
            resized_h = (int)(srcImage.rows * ratio);
        } else {
            resized_w = (int)(srcImage.cols * ratio);
            resized_h = modelHeight_;
        }

        cv::Mat resizedImage;
        cv::resize(rgbImage, resizedImage, cv::Size(resized_w, resized_h));

        cv::Mat canvas(modelHeight_, modelWidth_, CV_8UC3, cv::Scalar(114, 114, 114));
        cv::Mat roi = canvas(cv::Rect(tx1, ty1, resized_w, resized_h));
        resizedImage.copyTo(roi);

        memcpy(hostPack_.data() + i * frame_bytes, canvas.ptr<uint8_t>(), frame_bytes);
    }

    aclrtMemcpyKind policy = (runMode_ == ACL_HOST) ?
                             ACL_MEMCPY_HOST_TO_DEVICE : ACL_MEMCPY_DEVICE_TO_DEVICE;
    aclError ret = aclrtMemcpy(batchImageBuf_, frame_bytes * images.size(),
                               hostPack_.data(), frame_bytes * images.size(), policy);
    if (ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Copy batch image data to device failed on device " << deviceId_
                  << ", error: " << ret << std::endl;
        return -1;
    }

    return 0;
}

int YoloV8_det::PreprocessAndForward(const std::vector<cv::Mat>& images,
                                     std::vector<InferenceOutput>& inferOutputs,
                                     AscendPreParams& pp, int index) {
    if (!is_initialized_ || images.empty() || index < 0 || index >= (int)models_.size()) {
        std::cerr << "[ERROR] PreprocessAndForward: invalid state" << std::endl;
        return -1;
    }

    if (SetCurrentContext() != 0) {
        return -1;
    }

    auto t0 = std::chrono::steady_clock::now();

    pp.txy.clear();
    pp.ratios.clear();
    pp.src_w.clear();
    pp.src_h.clear();

    const size_t frame_bytes = (size_t)modelWidth_ * modelHeight_ * 3;
    // 动态 batch 模型：缓冲按 max batch 分配、Execute 按 max batch 大小传入
    // （消除 "Input size verify failed" 警告，实际帧数由 SetDynamicBatchSize 声明）；
    // 静态模型按实际帧数分配。
    const size_t alloc_frames = isDynamicBatch_ ? (size_t)modelMaxBatch_ : images.size();
    const size_t need = frame_bytes * alloc_frames;

    if (batchImageBufSize_ < need) {
        if (batchImageBuf_ != nullptr) {
            aclrtFree(batchImageBuf_);
            batchImageBuf_ = nullptr;
            batchImageBufSize_ = 0;
        }
        aclError ret = aclrtMalloc(&batchImageBuf_, need, ACL_MEM_MALLOC_HUGE_FIRST);
        if (ret != ACL_SUCCESS) {
            std::cerr << "[ERROR] Malloc batch device buffer (" << need
                      << " bytes) failed on device " << deviceId_
                      << ", error: " << ret << std::endl;
            return -1;
        }
        batchImageBufSize_ = need;
    }

    if (hostPack_.size() < frame_bytes * images.size()) {
        hostPack_.resize(frame_bytes * images.size());
    }

    // 逐帧 letterbox（与单帧 pre_process 完全一致：BGR→RGB、等比缩放、114 灰边）
    // 两段式：先串行算好每帧参数（极快），再并行做重活的 cvtColor+resize+拼包，
    // 消除 batch 内 CPU 预处理串行瓶颈
    pp.txy.reserve(images.size());
    pp.ratios.reserve(images.size());
    pp.src_w.reserve(images.size());
    pp.src_h.reserve(images.size());
    for (size_t i = 0; i < images.size(); i++) {
        const cv::Mat& srcImage = images[i];
        if (srcImage.empty()) {
            std::cerr << "[ERROR] Batch image[" << i << "] is empty" << std::endl;
            return -1;
        }

        bool isAlignWidth = false;
        float ratio = get_aspect_scaled_ratio(srcImage.cols, srcImage.rows,
                                              modelWidth_, modelHeight_, &isAlignWidth);

        int tx1 = 0, ty1 = 0;
        if (isAlignWidth) {
            int resized_h = (int)(srcImage.rows * ratio);
            ty1 = (modelHeight_ - resized_h) / 2;
        } else {
            int resized_w = (int)(srcImage.cols * ratio);
            tx1 = (modelWidth_ - resized_w) / 2;
        }

        pp.txy.push_back(std::make_pair(tx1, ty1));
        pp.ratios.push_back(std::make_pair(ratio, ratio));
        pp.src_w.push_back(srcImage.cols);
        pp.src_h.push_back(srcImage.rows);
    }

    // 并行 letterbox：每帧一个 worker，写入 hostPack_ 互不重叠的槽位
    {
        std::vector<std::thread> workers;
        workers.reserve(images.size());
        for (size_t i = 0; i < images.size(); i++) {
            workers.emplace_back([this, &images, &pp, i, frame_bytes]() {
                const cv::Mat& srcImage = images[i];
                bool isAlignWidth = false;
                float ratio = get_aspect_scaled_ratio(srcImage.cols, srcImage.rows,
                                                      modelWidth_, modelHeight_, &isAlignWidth);
                int tx1 = pp.txy[i].first;
                int ty1 = pp.txy[i].second;

                cv::Mat rgbImage;
                cv::cvtColor(srcImage, rgbImage, cv::COLOR_BGR2RGB);

                int resized_w, resized_h;
                if (isAlignWidth) {
                    resized_w = modelWidth_;
                    resized_h = (int)(srcImage.rows * ratio);
                } else {
                    resized_w = (int)(srcImage.cols * ratio);
                    resized_h = modelHeight_;
                }

                cv::Mat resizedImage;
                cv::resize(rgbImage, resizedImage, cv::Size(resized_w, resized_h));

                cv::Mat canvas(modelHeight_, modelWidth_, CV_8UC3, cv::Scalar(114, 114, 114));
                cv::Mat roi = canvas(cv::Rect(tx1, ty1, resized_w, resized_h));
                resizedImage.copyTo(roi);

                memcpy(hostPack_.data() + i * frame_bytes, canvas.ptr<uint8_t>(), frame_bytes);
            });
        }
        for (auto& w : workers) {
            w.join();
        }
    }

    const size_t copy_bytes = frame_bytes * images.size();
    aclrtMemcpyKind policy = (runMode_ == ACL_HOST) ?
                             ACL_MEMCPY_HOST_TO_DEVICE : ACL_MEMCPY_DEVICE_TO_DEVICE;
    aclError ret = aclrtMemcpy(batchImageBuf_, copy_bytes, hostPack_.data(), copy_bytes, policy);
    if (ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Copy batch image data to device failed on device " << deviceId_
                  << ", error: " << ret << std::endl;
        return -1;
    }

    auto t1 = std::chrono::steady_clock::now();

    // 动态 batch 前向（batch_n 不得超过模型 max batch）
    if ((int)images.size() > modelMaxBatch_) {
        std::cerr << "[ERROR] PreprocessAndForward: batch_n=" << images.size()
                  << " exceeds model max batch " << modelMaxBatch_ << std::endl;
        return -1;
    }
    AclLiteError exe_ret = models_[index]->Execute(inferOutputs, batchImageBuf_,
                                                   (uint32_t)(modelMaxBatch_ * g_imageDataSize_),
                                                   (uint32_t)images.size());
    if (exe_ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Execute batch model failed on device " << deviceId_
                  << ", batch_n=" << images.size() << ", errorCode is " << exe_ret << std::endl;
        return -1;
    }

    auto t2 = std::chrono::steady_clock::now();
    LOG_DEBUG("[ascend-det] pre=%.1fms infer=%.1fms batch_n=%d",
              std::chrono::duration<double, std::milli>(t1 - t0).count(),
              std::chrono::duration<double, std::milli>(t2 - t1).count(),
              (int)images.size());

    return 0;
}

int YoloV8_det::PostProcessFrom(const std::vector<InferenceOutput>& inferOutputs,
                                int batch_n, const AscendPreParams& pp,
                                std::vector<YoloV8BoxVec>& boxes_batch) {
    if (!is_initialized_ || inferOutputs.empty() || batch_n <= 0) {
        std::cerr << "[ERROR] PostProcessFrom: invalid state" << std::endl;
        return -1;
    }

    if (batch_n > modelMaxBatch_) {
        std::cerr << "[ERROR] PostProcessFrom: batch_n=" << batch_n
                  << " exceeds model max batch " << modelMaxBatch_ << std::endl;
        return -1;
    }

    boxes_batch.clear();
    boxes_batch.resize(batch_n);

    float* base = static_cast<float*>(inferOutputs[0].data.get());
    size_t total_elements = inferOutputs[0].size / sizeof(float);
    size_t num_features = 4 + classNum_;
    // 动态 batch 输出缓冲按 max batch 分配：每帧偏移 = total / max_batch
    size_t per_image_elements = total_elements / modelMaxBatch_;
    size_t num_boxes = per_image_elements / num_features;

    for (int b = 0; b < batch_n; b++) {
        float* classBuff = base + b * per_image_elements;
        YoloV8BoxVec raw_boxes;

        for (size_t i = 0; i < num_boxes; ++i) {
            float cx = classBuff[0 * num_boxes + i];
            float cy = classBuff[1 * num_boxes + i];
            float w  = classBuff[2 * num_boxes + i];
            float h  = classBuff[3 * num_boxes + i];

            bool need_normalize = false;
            if (cx > 1.0f || cy > 1.0f || w > 1.0f || h > 1.0f) {
                need_normalize = true;
            }

            float normalized_cx, normalized_cy, normalized_w, normalized_h;
            if (need_normalize) {
                normalized_cx = cx / modelWidth_;
                normalized_cy = cy / modelHeight_;
                normalized_w = w / modelWidth_;
                normalized_h = h / modelHeight_;
            } else {
                normalized_cx = cx;
                normalized_cy = cy;
                normalized_w = w;
                normalized_h = h;
            }

            if (normalized_cx < 0 || normalized_cx > 1 ||
                normalized_cy < 0 || normalized_cy > 1 ||
                normalized_w <= 0 || normalized_w > 1 ||
                normalized_h <= 0 || normalized_h > 1) {
                continue;
            }

            float x1 = (normalized_cx - normalized_w / 2.0f) * modelWidth_;
            float y1 = (normalized_cy - normalized_h / 2.0f) * modelHeight_;
            float x2 = (normalized_cx + normalized_w / 2.0f) * modelWidth_;
            float y2 = (normalized_cy + normalized_h / 2.0f) * modelHeight_;

            float maxValue = 0;
            size_t maxIndex = 0;
            for (size_t j = 0; j < (size_t)classNum_; ++j) {
                float value = classBuff[(4 + j) * num_boxes + i];
                if (value > maxValue) {
                    maxIndex = j;
                    maxValue = value;
                }
            }

            if (maxValue > 1.0f) {
                maxValue = 1.0f / (1.0f + expf(-maxValue));
            }

            if (maxValue > confThreshold_) {
                YoloV8Box box;
                box.x1 = x1;
                box.y1 = y1;
                box.x2 = x2;
                box.y2 = y2;
                box.score = maxValue;
                box.class_id = maxIndex;
                raw_boxes.push_back(box);
            }
        }

        NMS(raw_boxes, nmsThreshold_);
        if (raw_boxes.size() > max_det_) {
            raw_boxes.erase(raw_boxes.begin() + max_det_, raw_boxes.end());
        }

        // 按 pp 中对应帧的 letterbox 参数还原到原图坐标
        if (b < (int)pp.txy.size() && b < (int)pp.ratios.size()) {
            int tx1 = pp.txy[b].first;
            int ty1 = pp.txy[b].second;
            float ratio_x = pp.ratios[b].first;
            float ratio_y = pp.ratios[b].second;
            for (auto& box : raw_boxes) {
                box.x1 = std::round((box.x1 - tx1) / ratio_x);
                box.y1 = std::round((box.y1 - ty1) / ratio_y);
                box.x2 = std::round((box.x2 - tx1) / ratio_x);
                box.y2 = std::round((box.y2 - ty1) / ratio_y);
            }
        }

        int src_w = (b < (int)pp.src_w.size()) ? pp.src_w[b] : srcWidth_;
        int src_h = (b < (int)pp.src_h.size()) ? pp.src_h[b] : srcHeight_;
        clip_boxes(raw_boxes, src_w, src_h);
        boxes_batch[b] = std::move(raw_boxes);
    }

    return 0;
}

int YoloV8_det::detect(std::vector<InferenceOutput>& inferOutputs, int index) {
    if (!is_initialized_) {
        std::cerr << "[ERROR] Detector not initialized" << std::endl;
        return -1;
    }

    if (index < 0 || index >= models_.size()) {
        std::cerr << "[ERROR] Invalid model index: " << index << std::endl;
        return -1;
    }

    if (SetCurrentContext() != 0) {
        return -1;
    }

    // 动态 batch 模型：单帧推理前必须设置 batch size=1，否则 aclmdlExecute 报 500002
    if (isDynamicBatch_) {
        AclLiteError dyn_ret = models_[index]->SetDynamicBatchSize(1);
        if (dyn_ret != ACL_SUCCESS) {
            std::cerr << "[ERROR] SetDynamicBatchSize(1) failed on device " << deviceId_
                      << ", errorCode is " << dyn_ret << std::endl;
            return -1;
        }
    }

    AclLiteError ret = models_[index]->Execute(inferOutputs);
    if (ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Execute model failed on device " << deviceId_
                  << ", errorCode is " << ret << std::endl;
        return -1;
    }

    return 0;
}

// 动态 batch 推理：batch_n 须为 om 转换时 --dynamic_batch_size 列表中的值之一。
// Execute(data, size, batchsize) 内部会自动创建含 ACL_DYNAMIC_TENSOR_NAME 的输入
// 数据集并调用 aclmdlSetDynamicBatchSize。
int YoloV8_det::detect_batch(std::vector<InferenceOutput>& inferOutputs,
                             int batch_n, int index) {
    if (!is_initialized_) {
        std::cerr << "[ERROR] Detector not initialized" << std::endl;
        return -1;
    }

    if (index < 0 || index >= (int)models_.size() || batch_n <= 0) {
        std::cerr << "[ERROR] Invalid model index or batch_n: " << index
                  << "/" << batch_n << std::endl;
        return -1;
    }

    if (batch_n > modelMaxBatch_) {
        std::cerr << "[ERROR] detect_batch: batch_n=" << batch_n
                  << " exceeds model max batch " << modelMaxBatch_ << std::endl;
        return -1;
    }

    if (SetCurrentContext() != 0) {
        return -1;
    }

    AclLiteError ret = models_[index]->Execute(inferOutputs, batchImageBuf_,
                                               (uint32_t)(modelMaxBatch_ * g_imageDataSize_),
                                               (uint32_t)batch_n);
    if (ret != ACL_SUCCESS) {
        std::cerr << "[ERROR] Execute batch model failed on device " << deviceId_
                  << ", batch_n=" << batch_n << ", errorCode is " << ret << std::endl;
        return -1;
    }

    return 0;
}

int YoloV8_det::argmax(float* data, int num) {
    float max_value = 0.0;
    int max_index = 0;
    for (int i = 0; i < num; ++i) {
        float value = data[i];
        if (value > max_value) {
            max_value = value;
            max_index = i;
        }
    }
    return max_index;
}

void YoloV8_det::NMS(YoloV8BoxVec& dets, float nmsConfidence) {
    if (dets.empty()) return;

    std::sort(dets.begin(), dets.end(), [](const YoloV8Box& a, const YoloV8Box& b) {
        return a.score > b.score;
    });

    std::vector<float> areas(dets.size());
    for (size_t i = 0; i < dets.size(); i++) {
        float width = dets[i].x2 - dets[i].x1;
        float height = dets[i].y2 - dets[i].y1;
        areas[i] = width * height;
    }

    for (size_t i = 0; i < dets.size(); i++) {
        if (dets[i].score == 0) continue;

        for (size_t j = i + 1; j < dets.size(); j++) {
            if (dets[j].score == 0) continue;

            if (dets[i].class_id != dets[j].class_id) continue;

            float xx1 = std::max(dets[i].x1, dets[j].x1);
            float yy1 = std::max(dets[i].y1, dets[j].y1);
            float xx2 = std::min(dets[i].x2, dets[j].x2);
            float yy2 = std::min(dets[i].y2, dets[j].y2);

            float w = std::max(0.0f, xx2 - xx1);
            float h = std::max(0.0f, yy2 - yy1);
            float inter = w * h;
            float iou = inter / (areas[i] + areas[j] - inter);

            if (iou > nmsConfidence) {
                dets[j].score = 0;
            }
        }
    }

    dets.erase(std::remove_if(dets.begin(), dets.end(),
                             [](const YoloV8Box& box) { return box.score == 0; }),
               dets.end());
}

void YoloV8_det::clip_boxes(YoloV8BoxVec& yolobox_vec, int src_w, int src_h) {
    for (auto& box : yolobox_vec) {
        box.x1 = std::max(0.0f, std::min(box.x1, (float)src_w));
        box.y1 = std::max(0.0f, std::min(box.y1, (float)src_h));
        box.x2 = std::max(0.0f, std::min(box.x2, (float)src_w));
        box.y2 = std::max(0.0f, std::min(box.y2, (float)src_h));
    }
}

int YoloV8_det::post_process(const std::vector<InferenceOutput>& inferOutputs,
                             YoloV8BoxVec& boxes) {
    if (!is_initialized_) {
        std::cerr << "[ERROR] Detector not initialized" << std::endl;
        return -1;
    }

    if (inferOutputs.empty()) {
        std::cerr << "[ERROR] No inference outputs on device " << deviceId_ << std::endl;
        return -1;
    }

    uint32_t outputDataBufId = 0;
    float *classBuff = static_cast<float *>(inferOutputs[outputDataBufId].data.get());
    size_t total_elements = inferOutputs[outputDataBufId].size / sizeof(float);
    size_t num_features = 4 + classNum_;
    // 输出缓冲按 max batch 分配（动态 batch om），单帧推理仅前 1×num_features×8400 有效
    size_t per_image_elements = total_elements / modelMaxBatch_;
    size_t num_boxes = per_image_elements / num_features;

    YoloV8BoxVec raw_boxes;

    for (size_t i = 0; i < num_boxes; ++i) {
        float cx = classBuff[0 * num_boxes + i];
        float cy = classBuff[1 * num_boxes + i];
        float w  = classBuff[2 * num_boxes + i];
        float h  = classBuff[3 * num_boxes + i];

        bool need_normalize = false;
        if (cx > 1.0f || cy > 1.0f || w > 1.0f || h > 1.0f) {
            need_normalize = true;
        }

        float normalized_cx, normalized_cy, normalized_w, normalized_h;

        if (need_normalize) {
            normalized_cx = cx / modelWidth_;
            normalized_cy = cy / modelHeight_;
            normalized_w = w / modelWidth_;
            normalized_h = h / modelHeight_;
        } else {
            normalized_cx = cx;
            normalized_cy = cy;
            normalized_w = w;
            normalized_h = h;
        }

        if (normalized_cx < 0 || normalized_cx > 1 ||
            normalized_cy < 0 || normalized_cy > 1 ||
            normalized_w <= 0 || normalized_w > 1 ||
            normalized_h <= 0 || normalized_h > 1) {
            continue;
        }

        float x1 = (normalized_cx - normalized_w / 2.0f) * modelWidth_;
        float y1 = (normalized_cy - normalized_h / 2.0f) * modelHeight_;
        float x2 = (normalized_cx + normalized_w / 2.0f) * modelWidth_;
        float y2 = (normalized_cy + normalized_h / 2.0f) * modelHeight_;

        float maxValue = 0;
        size_t maxIndex = 0;

        for (size_t j = 0; j < (size_t)classNum_; ++j) {
            float value = classBuff[(4 + j) * num_boxes + i];
            if (value > maxValue) {
                maxIndex = j;
                maxValue = value;
            }
        }

        if (maxValue > 1.0f) {
            maxValue = 1.0f / (1.0f + expf(-maxValue));
        }

        if (maxValue > confThreshold_) {
            YoloV8Box box;
            box.x1 = x1;
            box.y1 = y1;
            box.x2 = x2;
            box.y2 = y2;
            box.score = maxValue;
            box.class_id = maxIndex;
            raw_boxes.push_back(box);
        }
    }

    NMS(raw_boxes, nmsThreshold_);

    if (raw_boxes.size() > max_det_) {
        raw_boxes.erase(raw_boxes.begin() + max_det_, raw_boxes.end());
    }

    if (!txy_batch.empty() && !ratios_batch.empty()) {
        int tx1 = txy_batch[0].first;
        int ty1 = txy_batch[0].second;
        float ratio_x = ratios_batch[0].first;
        float ratio_y = ratios_batch[0].second;

        for (auto& box : raw_boxes) {
            box.x1 = std::round((box.x1 - tx1) / ratio_x);
            box.y1 = std::round((box.y1 - ty1) / ratio_y);
            box.x2 = std::round((box.x2 - tx1) / ratio_x);
            box.y2 = std::round((box.y2 - ty1) / ratio_y);
        }
    }

    clip_boxes(raw_boxes, srcWidth_, srcHeight_);
    boxes = raw_boxes;

    return 0;
}

int YoloV8_det::post_process_batch(const std::vector<InferenceOutput>& inferOutputs,
                                   std::vector<YoloV8BoxVec>& boxes_batch,
                                   int batch_n) {
    if (!is_initialized_) {
        std::cerr << "[ERROR] Detector not initialized" << std::endl;
        return -1;
    }

    if (inferOutputs.empty() || batch_n <= 0) {
        std::cerr << "[ERROR] Batch post_process: invalid inputs" << std::endl;
        return -1;
    }

    boxes_batch.clear();
    boxes_batch.resize(batch_n);

    if (batch_n > modelMaxBatch_) {
        std::cerr << "[ERROR] Batch post_process: batch_n=" << batch_n
                  << " exceeds model max batch " << modelMaxBatch_ << std::endl;
        return -1;
    }

    float* base = static_cast<float*>(inferOutputs[0].data.get());
    size_t total_elements = inferOutputs[0].size / sizeof(float);
    size_t num_features = 4 + classNum_;
    // 动态 batch 输出缓冲按 max batch 分配：每帧偏移 = total / max_batch
    // （静态 batch=1 模型时 modelMaxBatch_=1，行为与单帧一致）
    size_t per_image_elements = total_elements / modelMaxBatch_;
    size_t num_boxes = per_image_elements / num_features;

    for (int b = 0; b < batch_n; b++) {
        float* classBuff = base + b * per_image_elements;
        YoloV8BoxVec raw_boxes;

        for (size_t i = 0; i < num_boxes; ++i) {
            float cx = classBuff[0 * num_boxes + i];
            float cy = classBuff[1 * num_boxes + i];
            float w  = classBuff[2 * num_boxes + i];
            float h  = classBuff[3 * num_boxes + i];

            bool need_normalize = false;
            if (cx > 1.0f || cy > 1.0f || w > 1.0f || h > 1.0f) {
                need_normalize = true;
            }

            float normalized_cx, normalized_cy, normalized_w, normalized_h;
            if (need_normalize) {
                normalized_cx = cx / modelWidth_;
                normalized_cy = cy / modelHeight_;
                normalized_w = w / modelWidth_;
                normalized_h = h / modelHeight_;
            } else {
                normalized_cx = cx;
                normalized_cy = cy;
                normalized_w = w;
                normalized_h = h;
            }

            if (normalized_cx < 0 || normalized_cx > 1 ||
                normalized_cy < 0 || normalized_cy > 1 ||
                normalized_w <= 0 || normalized_w > 1 ||
                normalized_h <= 0 || normalized_h > 1) {
                continue;
            }

            float x1 = (normalized_cx - normalized_w / 2.0f) * modelWidth_;
            float y1 = (normalized_cy - normalized_h / 2.0f) * modelHeight_;
            float x2 = (normalized_cx + normalized_w / 2.0f) * modelWidth_;
            float y2 = (normalized_cy + normalized_h / 2.0f) * modelHeight_;

            float maxValue = 0;
            size_t maxIndex = 0;
            for (size_t j = 0; j < (size_t)classNum_; ++j) {
                float value = classBuff[(4 + j) * num_boxes + i];
                if (value > maxValue) {
                    maxIndex = j;
                    maxValue = value;
                }
            }

            if (maxValue > 1.0f) {
                maxValue = 1.0f / (1.0f + expf(-maxValue));
            }

            if (maxValue > confThreshold_) {
                YoloV8Box box;
                box.x1 = x1;
                box.y1 = y1;
                box.x2 = x2;
                box.y2 = y2;
                box.score = maxValue;
                box.class_id = maxIndex;
                raw_boxes.push_back(box);
            }
        }

        NMS(raw_boxes, nmsThreshold_);
        if (raw_boxes.size() > max_det_) {
            raw_boxes.erase(raw_boxes.begin() + max_det_, raw_boxes.end());
        }

        // 按 batch 内对应帧的 letterbox 参数还原到原图坐标
        if (b < (int)txy_batch.size() && b < (int)ratios_batch.size()) {
            int tx1 = txy_batch[b].first;
            int ty1 = txy_batch[b].second;
            float ratio_x = ratios_batch[b].first;
            float ratio_y = ratios_batch[b].second;
            for (auto& box : raw_boxes) {
                box.x1 = std::round((box.x1 - tx1) / ratio_x);
                box.y1 = std::round((box.y1 - ty1) / ratio_y);
                box.x2 = std::round((box.x2 - tx1) / ratio_x);
                box.y2 = std::round((box.y2 - ty1) / ratio_y);
            }
        }

        int src_w = (b < (int)batch_src_w_.size()) ? batch_src_w_[b] : srcWidth_;
        int src_h = (b < (int)batch_src_h_.size()) ? batch_src_h_[b] : srcHeight_;
        clip_boxes(raw_boxes, src_w, src_h);
        boxes_batch[b] = std::move(raw_boxes);
    }

    return 0;
}

int YoloV8_det::Detect(const cv::Mat& image, YoloV8BoxVec& boxes, int index) {
    if (!is_initialized_) {
        std::cerr << "[ERROR] Detector not initialized" << std::endl;
        return -1;
    }

    aclrtSetDevice(deviceId_);

    if (SetCurrentContext() != 0) {
        return -1;
    }

    int ret = pre_process(image);
    if (ret != 0) {
        std::cerr << "[ERROR] Pre-process failed on device " << deviceId_ << std::endl;
        return -1;
    }

    std::vector<InferenceOutput> inferOutputs;
    ret = detect(inferOutputs, index);
    if (ret != 0) {
        std::cerr << "[ERROR] Inference failed on device " << deviceId_ << std::endl;
        return -1;
    }

    ret = post_process(inferOutputs, boxes);
    if (ret != 0) {
        std::cerr << "[ERROR] Post-process failed on device " << deviceId_ << std::endl;
        return -1;
    }

    return 0;
}

int YoloV8_det::DetectBatch(const std::vector<cv::Mat>& images,
                            std::vector<YoloV8BoxVec>& boxes_batch, int index) {
    if (!is_initialized_) {
        std::cerr << "[ERROR] Detector not initialized" << std::endl;
        return -1;
    }

    if (images.empty()) {
        std::cerr << "[ERROR] DetectBatch: no images" << std::endl;
        return -1;
    }

    // 真正的 batch 推理：batch 预处理 → 动态 batch 前向 → batch 后处理
    if (pre_process_batch(images) != 0) {
        return -1;
    }

    std::vector<InferenceOutput> inferOutputs;
    if (detect_batch(inferOutputs, (int)images.size(), index) != 0) {
        return -1;
    }

    return post_process_batch(inferOutputs, boxes_batch, (int)images.size());
}

void YoloV8_det::draw_result(cv::Mat& img, YoloV8BoxVec& result) {
    for (const auto& box : result) {
        if (box.score < confThreshold_) continue;

        int left = box.x1;
        int top = box.y1;
        int right = box.x2;
        int bottom = box.y2;

        int color_idx = box.class_id % colors.size();
        cv::Scalar color(colors[color_idx][0], colors[color_idx][1], colors[color_idx][2]);

        cv::rectangle(img, cv::Point(left, top), cv::Point(right, bottom), color, 2);

        std::string label;
        if (box.class_id < coco_labels.size()) {
            label = coco_labels[box.class_id];
        } else {
            label = "class_" + std::to_string(box.class_id);
        }
        label += ": " + std::to_string(box.score).substr(0, 4);

        int baseline = 0;
        cv::Size text_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);

        cv::rectangle(img,
                      cv::Point(left, top - text_size.height - 5),
                      cv::Point(left + text_size.width, top),
                      color, cv::FILLED);

        cv::putText(img, label,
                    cv::Point(left, top - 5),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1);
    }
}

void YoloV8_det::Release() {
    Cleanup();
}