// SPDX-License-Identifier: MIT
// sim 后端与单元测试共用的合成目标 / YOLOv5 raw logits 编码工具（仅头文件）
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "postprocess.h"
#include "types.h"

namespace edgecam {

// 画面中移动的橙色目标矩形（源帧像素坐标）。SimDecoder 画它，SimNpuCore 检测它。
inline void sim_target_rect(uint64_t seq, int w, int h, int* x, int* y, int* rw, int* rh) {
    float t = static_cast<float>(seq % 60) / 59.0f;
    *rw = w * 18 / 100;
    *rh = h * 22 / 100;
    int mx = w / 10;
    int my = h / 10;
    int sx = w - 2 * mx - *rw;
    int sy = h - 2 * my - *rh;
    if (sx < 1) sx = 1;
    if (sy < 1) sy = 1;
    *x = mx + static_cast<int>(sx * t);
    float v = 0.5f * (1.0f - std::cos(t * 6.2831853f));  // 0 -> 1 -> 0
    *y = my + static_cast<int>(sy * v);
}

inline float logit_of(float p) {
    if (p < 1e-3f) p = 1e-3f;
    if (p > 0.999f) p = 0.999f;
    return std::log(p / (1.0f - p));
}

// 初始化三个 raw 输出张量，全部填充负 logit（sigmoid ≈ 6e-6）
inline void init_yolov5_outputs(std::vector<Tensor>* outputs, int input_w, int input_h, int nc,
                                float fill_logit = -12.0f) {
    outputs->clear();
    outputs->resize(3);
    for (int i = 0; i < 3; ++i) {
        int H = input_h / kYoloStrides[i];
        int W = input_w / kYoloStrides[i];
        Tensor& t = (*outputs)[i];
        t.dims = {1, 3 * (5 + nc), H, W};
        t.data.assign(static_cast<size_t>(t.dims[1]) * H * W, fill_logit);
    }
}

// 向 outputs[scale_idx] 的 (anchor_idx) 写入一个目标框的 logits。
// cx,cy,bw,bh 为模型输入（letterbox 画布）像素坐标；conf 为最终目标置信度（obj * cls）。
inline void encode_yolov5_box(std::vector<Tensor>* outputs, int scale_idx,
                              float cx, float cy, float bw, float bh,
                              int cls, float conf, int anchor_idx) {
    if (scale_idx < 0 || scale_idx >= 3 || anchor_idx < 0 || anchor_idx >= 3) return;
    Tensor& t = (*outputs)[scale_idx];
    if (t.dims.size() != 4) return;
    const int stride = kYoloStrides[scale_idx];
    const int C = t.dims[1];
    const int H = t.dims[2];
    const int W = t.dims[3];
    if (C % 3 != 0) return;
    const int no = C / 3;
    const int nc = no - 5;
    if (nc <= 0 || cls < 0 || cls >= nc) return;

    int gx = static_cast<int>(std::floor(cx / stride));
    int gy = static_cast<int>(std::floor(cy / stride));
    if (gx < 0) gx = 0;
    if (gy < 0) gy = 0;
    if (gx >= W) gx = W - 1;
    if (gy >= H) gy = H - 1;

    // 反推 sigmoid(tx)：cx = (sigmoid(tx)*2 - 0.5 + gx) * stride
    float stx = (cx / stride - gx + 0.5f) * 0.5f;
    float sty = (cy / stride - gy + 0.5f) * 0.5f;
    // 反推 sigmoid(tw)：bw = (sigmoid(tw)*2)^2 * anchor_w
    const float aw = kYoloAnchors[scale_idx][anchor_idx][0];
    const float ah = kYoloAnchors[scale_idx][anchor_idx][1];
    float stw = 0.5f * std::sqrt(std::max(1e-3f, bw / aw));
    float sth = 0.5f * std::sqrt(std::max(1e-3f, bh / ah));
    stw = std::min(stw, 0.98f);
    sth = std::min(sth, 0.98f);
    stx = std::min(std::max(stx, 0.01f), 0.99f);
    sty = std::min(std::max(sty, 0.01f), 0.99f);

    // 目标置信度 = sigmoid(obj) * sigmoid(cls)
    float obj_p = 0.95f;
    float cls_p = conf / obj_p;
    if (cls_p > 0.99f) {
        cls_p = 0.99f;
        obj_p = std::min(0.99f, conf / cls_p);
    }

    auto set = [&](int a, int k, float v) {
        size_t idx = (static_cast<size_t>(a * no + k) * H + gy) * W + gx;
        t.data[idx] = v;
    };
    set(anchor_idx, 0, logit_of(stx));
    set(anchor_idx, 1, logit_of(sty));
    set(anchor_idx, 2, logit_of(stw));
    set(anchor_idx, 3, logit_of(sth));
    set(anchor_idx, 4, logit_of(obj_p));
    set(anchor_idx, 5 + cls, logit_of(cls_p));
}

}  // namespace edgecam
