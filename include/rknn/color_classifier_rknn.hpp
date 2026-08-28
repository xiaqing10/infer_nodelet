#ifndef COLOR_CLASSIFIER_RKNN_H
#define COLOR_CLASSIFIER_RKNN_H

#include <iostream>
#include <vector>
#include <string>
#include <cstring>
#include <mutex>
#include <cmath>
#include <algorithm>
#include "opencv2/opencv.hpp"
#include "rknn_api.h"

struct ClsRetData {
    int label;
    float confidence;
};

// 基于 RKNN 的车辆颜色分类器（全局共享，供所有相机复用）
class RknnColorClassifier {
public:
    RknnColorClassifier() {}
    ~RknnColorClassifier();

    int Init(const std::string& model_path);
    ClsRetData inference(cv::Mat& img);

private:
    rknn_context ctx = 0;
    rknn_input_output_num io_num;
    rknn_tensor_attr* input_attrs = nullptr;
    rknn_tensor_attr* output_attrs = nullptr;
    std::mutex cls_mutex_;

    int net_h = 224;
    int net_w = 224;
    int out_classes = 0;
    bool is_quant_ = false;

    // 数值稳定的 softmax，返回各类概率
    std::vector<float> softmax(const float* prob, int n) const;
    void release();
};

#endif // COLOR_CLASSIFIER_RKNN_H
