// SPDX-License-Identifier: MIT
// YOLOv5 后处理：模型输出契约、anchor/stride 常量、letterbox 计算
//
// 模型输出契约（与 model/export_rknn.py 一致）：
//   3 个输出张量，NCHW float32：
//     [1, 255, 80, 80]  stride 8
//     [1, 255, 40, 40]  stride 16
//     [1, 255, 20, 20]  stride 32
//   通道布局：anchor-major，每个 anchor 85 维 = [tx, ty, tw, th, obj, cls0..cls79]
//   所有值均为 raw logits（未经过 sigmoid，也未做 grid/anchor 解码），
//   sigmoid 与框解码在 CPU 后处理中完成。输出顺序任意，后处理按 H/W 与 stride 对应。
#pragma once

#include "config.h"
#include "types.h"

namespace edgecam {

inline constexpr int kYoloStrides[3] = {8, 16, 32};

// YOLOv5 在 640 输入尺度下的 anchor（单位：像素）
inline constexpr float kYoloAnchors[3][3][2] = {
    {{10.f, 13.f}, {16.f, 30.f}, {33.f, 23.f}},       // P3/8
    {{30.f, 61.f}, {62.f, 45.f}, {59.f, 119.f}},      // P4/16
    {{116.f, 90.f}, {156.f, 198.f}, {373.f, 326.f}},  // P5/32
};

inline constexpr int kYoloMaxDetections = 100;

LetterboxInfo compute_letterbox(int src_w, int src_h, int input_w, int input_h);

// 输入：RKNN 的 float 输出张量 + Config + letterbox 参数
// 返回：源帧像素坐标下的检测结果（已做 sigmoid、框解码、按类 NMS、letterbox 反变换），按 conf 降序
std::vector<Detection> postprocess_yolov5(const std::vector<Tensor>& outputs,
                                          const Config& cfg,
                                          const LetterboxInfo& lb);

}  // namespace edgecam
