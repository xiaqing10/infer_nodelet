#ifndef ASCEND_PIPELINE_H
#define ASCEND_PIPELINE_H

#include "batch_pipeline_base.hpp"
#include "ascend/detector_ascend.hpp"
#include <memory>
#include <mutex>

// ASCEND 全局动态 batch 流水线（参照 NvidiaPipeline 结构）：
// init 后由 batch_preprocess_thread 调 preprocessAndForward（pre+forward+post 一次完成，
// detections 直接填充），batch_postprocess_thread 调 postProcess 仅做按相机分发。
// 模型须以 atc --dynamic_batch_size=1,2,4,... 转换（含静态 AIPP 时输入为
// [N,640,640,3] RGB888_U8，由检测器内部完成 letterbox 打包）。
class AscendPipeline : public BatchPipeline {
public:
    int init(const std::string& model_path) override;
    int init(const std::string& model_path, int device_id);

    int preprocessAndForward(
        std::vector<BatchFrameData>& batch_frames,
        InferResult& result) override;

    int postProcess(InferResult& result) override;

    int getBatchSize() const override { return batch_size_; }

    // 目标 batch 大小（须为 om 转换时 --dynamic_batch_size 列表中的值之一）
    void setBatchSize(int b) { batch_size_ = b; }

    void setDetectThresholds(float conf, float nms) override {
        detector_.setDetectThresholds(conf, nms);
    }

    YoloV8_det& getDetector() { return detector_; }

private:
    // pre 线程独占调用检测器，无需加锁；预留以便未来多 worker
    mutable std::mutex mtx_;
    YoloV8_det detector_;
    int batch_size_ = 4;
};

#endif // ASCEND_PIPELINE_H
