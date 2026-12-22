#ifndef YOLOV8_DET_NVIDIA_H
#define YOLOV8_DET_NVIDIA_H

#include <iostream>
#include <fstream>
#include <vector>
#include <memory>
#include <cuda_runtime.h>
#include "NvInfer.h"
#include "NvInferPlugin.h"
#include "opencv2/opencv.hpp"
#include "utils.hpp"

#define CHECK(call)                                                                    \
    do {                                                                               \
        const cudaError_t error_code = call;                                           \
        if (error_code != cudaSuccess) {                                               \
            printf("CUDA Error:\n");                                                   \
            printf("    File:       %s\n", __FILE__);                                  \
            printf("    Line:       %d\n", __LINE__);                                  \
            printf("    Error code: %d\n", error_code);                                \
            printf("    Error text: %s\n", cudaGetErrorString(error_code));            \
            exit(1);                                                                   \
        }                                                                              \
    } while (0)

class Logger: public nvinfer1::ILogger {
public:
    nvinfer1::ILogger::Severity reportableSeverity;

    explicit Logger(nvinfer1::ILogger::Severity severity = nvinfer1::ILogger::Severity::kINFO):
        reportableSeverity(severity)
    {
    }

    void log(nvinfer1::ILogger::Severity severity, const char* msg) noexcept override
    {
        if (severity > reportableSeverity) {
            return;
        }
        switch (severity) {
            case nvinfer1::ILogger::Severity::kINTERNAL_ERROR:
                std::cerr << "INTERNAL_ERROR: ";
                break;
            case nvinfer1::ILogger::Severity::kERROR:
                std::cerr << "ERROR: ";
                break;
            case nvinfer1::ILogger::Severity::kWARNING:
                std::cerr << "WARNING: ";
                break;
            case nvinfer1::ILogger::Severity::kINFO:
                std::cerr << "INFO: ";
                break;
            default:
                std::cerr << "VERBOSE: ";
                break;
        }
        std::cerr << msg << std::endl;
    }
};

inline int get_size_by_dims(const nvinfer1::Dims& dims)
{
    int size = 1;
    for (int i = 0; i < dims.nbDims; i++) {
        size *= dims.d[i];
    }
    return size;
}

inline int type_to_size(const nvinfer1::DataType& dataType)
{
    switch (dataType) {
        case nvinfer1::DataType::kFLOAT:
            return 4;
        case nvinfer1::DataType::kHALF:
            return 2;
        case nvinfer1::DataType::kINT32:
            return 4;
        case nvinfer1::DataType::kINT8:
            return 1;
        case nvinfer1::DataType::kBOOL:
            return 1;
        default:
            return 4;
    }
}

inline static float clamp(float val, float min, float max)
{
    return val > min ? (val < max ? val : max) : min;
}

struct Binding {
    size_t         size  = 1;
    size_t         dsize = 1;
    nvinfer1::Dims dims;
    std::string    name;
};

struct PreParam {
    float ratio  = 1.0f;
    float dw     = 0.0f;
    float dh     = 0.0f;
    float height = 0;
    float width  = 0;
};

struct YoloV8Box {
    float x1, y1, x2, y2;
    float score;
    int class_id;
};

using YoloV8BoxVec = std::vector<YoloV8Box>;

class YoloV8_det {
public:
    YoloV8_det() = default;
    ~YoloV8_det();

    int Init(const std::string& engine_file_path, int num_labels = 10);
    void setDetectThresholds(float conf, float nms) { score_thres_ = conf; iou_thres_ = nms; }
    int Detect(const cv::Mat& image, YoloV8BoxVec& boxes, int index = 0);
    void draw_result(cv::Mat& img, YoloV8BoxVec& result);

    // Batch 推理接口（双缓冲 + 非阻塞异步，实现 CPU letterbox 与 GPU 推理重叠）
    int pre_process(const std::vector<cv::Mat>& images);   // 仅做 letterbox 写入当前缓冲槽位，不 h2d
    int submit_batch();                                     // h2d + enqueue + d2h（异步，不阻塞）
    int sync_batch();                                       // cudaStreamSynchronize，等待上一次提交的 GPU 完成
    int forward();
    // 将当前 batch 的中间数据（letterbox 参数 + 原始输出）导出，随 InferResult 传给 post 线程。
    // 避免 pre/post 两个线程并发访问检测器内部共享缓冲时被下一个 batch 覆盖（轨迹闪烁根因）。
    void export_batch_data(std::vector<PreParam>& pparams, std::vector<float>& output);
    // 从导出的 per-batch 数据解码（不读取内部共享状态，与 sophon 对齐）
    int post_process(const std::vector<PreParam>& pparams, const std::vector<float>& output,
                     std::vector<YoloV8BoxVec>& boxes, float score_thres = 0.25f,
                     float iou_thres = 0.65f, int topk = 100);
    int getBatchSize() const;

private:
    void make_pipe(bool warmup = false);
    void letterbox(const cv::Mat& image, cv::Mat& out, cv::Size& size);
    // 线程安全版 letterbox：返回每帧独立的 PreParam（供 batch pre_process 多线程并行使用）。
    PreParam letterbox_th(const cv::Mat& image, cv::Mat& out, cv::Size& size);
    void copy_from_Mat(const cv::Mat& image, cv::Size& size);
    void infer();
    void postprocess(YoloV8BoxVec& boxes, float score_thres = 0.25f,
                     float iou_thres = 0.65f, int topk = 100);
    // batch 推理：逐帧保存的预处理参数（post_process 按帧恢复使用）。
    // 双缓冲，与 host_buf_[2] 槽位对应，pre_process 写本批槽位，export 读上一批槽位。
    std::vector<PreParam> pparam_batch_[2];

    int num_bindings = 0;
    int num_inputs  = 0;
    int num_outputs = 0;
    std::vector<Binding> input_bindings;
    std::vector<Binding> output_bindings;
    std::vector<void*> host_ptrs;
    std::vector<void*> device_ptrs;

    int model_num_labels = 10;

    float score_thres_ = 0.25f;  // 检测置信度阈值（单帧 Detect 路径使用）
    float iou_thres_ = 0.65f;    // 检测 NMS IoU 阈值（单帧 Detect 路径使用）
    int topk_ = 100;

    PreParam pparam;

    // 预分配的 batch 输入缓冲（host 侧，max_batch*per_img），避免每批重新 malloc/清零。
    // 双缓冲：CPU letterbox 写 buf[buf_index_]，GPU 推理读另一块，二者重叠互不覆盖。
    std::vector<float> host_buf_[2];
    // 双缓冲的 device 输入缓冲（对应 host_buf_[2]），h2d 与 GPU 推理交替使用。
    void* device_in_[2] = {nullptr, nullptr};
    int buf_index_ = 0;          // 当前 CPU 写入的缓冲槽位（0/1）
    int pending_batch_ = 0;      // 上一次已提交（GPU 尚未同步）的 batch 大小
    bool has_pending_ = false;   // 是否有已提交待同步的批次

    nvinfer1::ICudaEngine*       engine  = nullptr;
    nvinfer1::IRuntime*          runtime = nullptr;
    nvinfer1::IExecutionContext* context = nullptr;
    cudaStream_t                 stream  = nullptr;
    Logger                       gLogger{nvinfer1::ILogger::Severity::kERROR};

    bool is_initialized_ = false;
};

#endif