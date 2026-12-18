// SPDX-License-Identifier: MIT
// 公共数据类型：dma-buf 缓冲、帧、检测结果、推理张量
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace edgecam {

enum class PixelFormat : uint32_t {
    NV12 = 0,   // Y 平面 + 交错 UV 平面（8bit，12bpp）
    RGB888,     // packed R,G,B
    BGRA8888,   // B,G,R,A —— 对应 DRM_FORMAT_XRGB8888（小端）
};

inline int bytes_per_pixel(PixelFormat f) {
    switch (f) {
        case PixelFormat::NV12: return 0;
        case PixelFormat::RGB888: return 3;
        case PixelFormat::BGRA8888: return 4;
    }
    return 0;
}

inline size_t image_size(uint32_t w, uint32_t h, PixelFormat f) {
    switch (f) {
        case PixelFormat::NV12: return static_cast<size_t>(w) * h * 3 / 2;
        case PixelFormat::RGB888: return static_cast<size_t>(w) * h * 3;
        case PixelFormat::BGRA8888: return static_cast<size_t>(w) * h * 4;
    }
    return 0;
}

// 行跨度（字节）：NV12 返回 Y 平面行字节数，其余返回整行字节数
inline uint32_t format_stride(uint32_t w, PixelFormat f) {
    if (f == PixelFormat::NV12) return w;
    return w * static_cast<uint32_t>(bytes_per_pixel(f));
}

// 一块可供硬件直接访问的图像缓冲。真实模式下 fd 为 dma-buf fd；
// sim 模式下 fd = -1，vaddr 指向堆内存。
struct DmaBuffer {
    int fd = -1;
    void* vaddr = nullptr;
    size_t size = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;   // 字节/行
    uint32_t vstride = 0;  // NV12: Y 平面行数（对齐后）
    PixelFormat format = PixelFormat::NV12;
    int index = 0;
    std::string name;
};

using BufferPtr = std::shared_ptr<DmaBuffer>;

struct Rect {
    int x = 0, y = 0, w = 0, h = 0;
};

// V4L2 采集到的一帧码流（只读视图，owner 由 source 用来归还缓冲）
struct PacketView {
    const uint8_t* data = nullptr;
    size_t size = 0;
    uint64_t pts_us = 0;
    uint32_t seq = 0;
    void* owner = nullptr;
};

enum class Codec { HEVC, H264 };

// letterbox 参数：源图按 scale 缩放后放到 640x640 画布的 (pad_x, pad_y)
struct LetterboxInfo {
    float scale = 1.0f;
    int pad_x = 0, pad_y = 0;
    int resized_w = 0, resized_h = 0;
    int src_w = 0, src_h = 0;
    int input_w = 640, input_h = 640;
};

// 检测框（默认使用源帧像素坐标；postprocess 输出前已从 letterbox 反变换）
struct Detection {
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    int cls = 0;
    float conf = 0;
};

// RKNN 输出张量（float32，正常为 NCHW）
struct Tensor {
    std::vector<int> dims;
    std::vector<float> data;
};

struct InferResult {
    uint64_t seq = 0;
    uint64_t pts_us = 0;
    int core_id = -1;
    std::vector<Detection> dets;  // 源帧像素坐标
    int src_w = 0, src_h = 0;
    double infer_ms = 0;
    double post_ms = 0;
};

struct TouchPoint {
    int x = 0, y = 0;  // 显示坐标（已应用触摸标定）
    bool down = false;
    uint64_t ts_ms = 0;
};

}  // namespace edgecam
