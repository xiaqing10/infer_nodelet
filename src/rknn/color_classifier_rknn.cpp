#include "color_classifier_rknn.hpp"

RknnColorClassifier::~RknnColorClassifier() {
    release();
}

void RknnColorClassifier::release() {
    if (input_attrs) { delete[] input_attrs; input_attrs = nullptr; }
    if (output_attrs) { delete[] output_attrs; output_attrs = nullptr; }
    if (ctx) { rknn_destroy(ctx); ctx = 0; }
}

std::vector<float> RknnColorClassifier::softmax(const float* prob, int n) const {
    std::vector<float> res(n);
    if (n <= 0) return res;
    float max_val = prob[0];
    for (int i = 1; i < n; i++) {
        if (prob[i] > max_val) max_val = prob[i];
    }
    float sum = 0.0f;
    for (int i = 0; i < n; i++) {
        res[i] = std::exp(prob[i] - max_val);
        sum += res[i];
    }
    if (sum > 0) {
        for (int i = 0; i < n; i++) res[i] /= sum;
    }
    return res;
}

int RknnColorClassifier::Init(const std::string& model_path) {
    FILE* fp = fopen(model_path.c_str(), "rb");
    if (!fp) {
        std::cerr << "[RknnColor] Failed to open model: " << model_path << std::endl;
        return -1;
    }
    fseek(fp, 0, SEEK_END);
    size_t model_size = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    void* model_data = malloc(model_size);
    size_t nread = fread(model_data, 1, model_size, fp);
    (void)nread;
    fclose(fp);

    int ret = rknn_init(&ctx, model_data, model_size, 0, NULL);
    free(model_data);
    if (ret < 0) {
        std::cerr << "[RknnColor] rknn_init failed: " << ret << std::endl;
        return ret;
    }

    ret = rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
    if (ret < 0) {
        std::cerr << "[RknnColor] rknn_query IO num failed: " << ret << std::endl;
        return ret;
    }

    input_attrs = new rknn_tensor_attr[io_num.n_input];
    memset(input_attrs, 0, sizeof(rknn_tensor_attr) * io_num.n_input);
    for (uint32_t i = 0; i < io_num.n_input; i++) {
        input_attrs[i].index = i;
        ret = rknn_query(ctx, RKNN_QUERY_INPUT_ATTR, &input_attrs[i], sizeof(rknn_tensor_attr));
        if (ret < 0) {
            std::cerr << "[RknnColor] rknn_query input attr failed: " << ret << std::endl;
            return ret;
        }
    }

    output_attrs = new rknn_tensor_attr[io_num.n_output];
    memset(output_attrs, 0, sizeof(rknn_tensor_attr) * io_num.n_output);
    for (uint32_t i = 0; i < io_num.n_output; i++) {
        output_attrs[i].index = i;
        ret = rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR, &output_attrs[i], sizeof(rknn_tensor_attr));
        if (ret < 0) {
            std::cerr << "[RknnColor] rknn_query output attr failed: " << ret << std::endl;
            return ret;
        }
    }

    // 自动探测输入尺寸
    int h_idx = input_attrs[0].fmt == RKNN_TENSOR_NCHW ? 2 : 1;
    int w_idx = input_attrs[0].fmt == RKNN_TENSOR_NCHW ? 3 : 2;
    if (input_attrs[0].n_dims >= 4) {
        net_h = input_attrs[0].dims[h_idx];
        net_w = input_attrs[0].dims[w_idx];
    }
    if (net_h <= 0 || net_w <= 0) { net_h = 224; net_w = 224; }

    // 自动探测输出类别数（输出张量最后一维）
    if (io_num.n_output > 0 && output_attrs[0].n_dims > 0) {
        out_classes = output_attrs[0].dims[output_attrs[0].n_dims - 1];
    }
    if (out_classes <= 0) out_classes = 8;

    if (output_attrs[0].qnt_type == RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC &&
        output_attrs[0].type == RKNN_TENSOR_INT8) {
        is_quant_ = true;
    }

    std::cout << "[RknnColor] Model initialized: " << net_w << "x" << net_h
              << ", " << out_classes << " classes, quant=" << is_quant_ << std::endl;
    return 0;
}

ClsRetData RknnColorClassifier::inference(cv::Mat& img) {
    ClsRetData ret_data;
    ret_data.label = -1;
    ret_data.confidence = 0.0f;
    if (!ctx || img.empty()) return ret_data;

    std::lock_guard<std::mutex> lock(cls_mutex_);

    cv::Mat rgb;
    cv::cvtColor(img, rgb, cv::COLOR_BGR2RGB);
    cv::Mat model_input;
    cv::resize(rgb, model_input, cv::Size(net_w, net_h));

    rknn_input inputs[1];
    memset(inputs, 0, sizeof(inputs));
    inputs[0].index = 0;
    inputs[0].type = RKNN_TENSOR_UINT8;
    inputs[0].size = net_w * net_h * 3;
    inputs[0].fmt = RKNN_TENSOR_NHWC;
    inputs[0].buf = model_input.data;

    int r = rknn_inputs_set(ctx, 1, inputs);
    if (r < 0) {
        std::cerr << "[RknnColor] rknn_inputs_set failed: " << r << std::endl;
        return ret_data;
    }
    r = rknn_run(ctx, nullptr);
    if (r < 0) {
        std::cerr << "[RknnColor] rknn_run failed: " << r << std::endl;
        return ret_data;
    }

    rknn_output outputs[1];
    memset(outputs, 0, sizeof(outputs));
    outputs[0].want_float = 1;
    outputs[0].is_prealloc = 0;
    r = rknn_outputs_get(ctx, 1, outputs, NULL);
    if (r < 0) {
        std::cerr << "[RknnColor] rknn_outputs_get failed: " << r << std::endl;
        return ret_data;
    }

    if (outputs[0].buf && outputs[0].size >= (size_t)out_classes * sizeof(float)) {
        const float* prob = static_cast<const float*>(outputs[0].buf);
        auto scores = softmax(prob, out_classes);
        int best = 0;
        for (int i = 1; i < out_classes; i++) {
            if (scores[i] > scores[best]) best = i;
        }
        ret_data.label = best + 1;   // 输出 1..N（与 Sophon/NVIDIA 一致）
        ret_data.confidence = scores[best];
    }

    rknn_outputs_release(ctx, 1, outputs);
    return ret_data;
}
