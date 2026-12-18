// SPDX-License-Identifier: MIT
// RGA 硬件加速：dma-buf 进、dma-buf 出，完成 letterbox 填充、缩放、色彩空间转换与旋转。
//
// 使用 librga 的 im2d 单任务接口（V1.0.0 风格，RK3588 / librga 2.x 可用）：
//   importbuffer_fd -> wrapbuffer_handle -> imfill / improcess -> releasebuffer_handle
// 说明：
//  - improcess(src, dst, srect, drect, usage) 支持源裁剪、目标偏移、缩放与 CSC 一步完成；
//    usage 携带旋转标志 (IM_HAL_TRANSFORM_ROT_90/180/270) 与 IM_SYNC（同步等待完成）。
//  - 宽度需按 16 像素对齐（RGB/BGRA 输出分辨率 640/800/1280 均满足）。
//  - 如所用 SDK 仅提供 im_handle_t 版本，请按 SDK 的 im2d.h 将本文件的 improcess 换成
//    im2d_create()/improcess(handle, ...)/im2d_destroy() 形式，其余逻辑不变。
#include <cstdio>
#include <string>

#include "hw_internal.h"

extern "C" {
#include "im2d.h"
#include "RgaUtils.h"
}

namespace edgecam {
namespace hw {
namespace {

int to_rga_format(PixelFormat f) {
    switch (f) {
        case PixelFormat::NV12: return RK_FORMAT_YCbCr_420_SP;
        case PixelFormat::RGB888: return RK_FORMAT_RGB_888;
        case PixelFormat::BGRA8888: return RK_FORMAT_BGRA_8888;
    }
    return RK_FORMAT_YCbCr_420_SP;
}

int rotation_to_usage(int deg) {
    switch (deg) {
        case 90: return IM_HAL_TRANSFORM_ROT_90;
        case 180: return IM_HAL_TRANSFORM_ROT_180;
        case 270: return IM_HAL_TRANSFORM_ROT_270;
        default: return 0;
    }
}

struct RgaWrap {
    rga_buffer_handle_t handle = 0;
    rga_buffer_t buf{};
    bool ok = false;
};

RgaWrap wrap_dmabuf(const BufferPtr& b) {
    RgaWrap w;
    if (!b || b->fd < 0) return w;
    const size_t need = image_size(b->width, b->height, b->format);
    const int size = static_cast<int>(b->size > need ? b->size : need);
    w.handle = importbuffer_fd(b->fd, size);
    if (!w.handle) return w;
    w.buf = wrapbuffer_handle(w.handle, static_cast<int>(b->width), static_cast<int>(b->height),
                              to_rga_format(b->format));
    // wstride 以像素为单位（RGB 类格式为 stride/bpp，NV12 为 Y 行字节数）。
    // 注意：RGA 对 RGB 输出宽度要求 16 像素对齐，选 640/800/1280 等分辨率即可满足。
    const int wstride_pix = (b->format == PixelFormat::NV12)
                                ? static_cast<int>(b->stride)
                                : static_cast<int>(b->stride / static_cast<uint32_t>(bytes_per_pixel(b->format)));
    w.buf.wstride = wstride_pix;
    w.buf.hstride = static_cast<int>(b->vstride ? b->vstride : b->height);
    w.ok = true;
    return w;
}

class RgaProcessor : public IRga {
public:
    bool open(std::string* /*err*/) override { return true; }
    void close() override {}

    bool fill(const BufferPtr& dst, const Rect& r, uint32_t rgba, std::string* err) override {
        RgaWrap d = wrap_dmabuf(dst);
        if (!d.ok) {
            if (err) *err = "RGA fill: importbuffer_fd/wrapbuffer 失败";
            return false;
        }
        im_rect dr{r.x, r.y, r.w, r.h};
        const IM_STATUS st = imfill(d.buf, dr, static_cast<int>(rgba), 1);
        releasebuffer_handle(d.handle);
        if (st != IM_STATUS_SUCCESS) {
            if (err) *err = "RGA imfill 失败, status=" + std::to_string(static_cast<int>(st));
            return false;
        }
        return true;
    }

    bool blit(const BufferPtr& src, const Rect& srect, const BufferPtr& dst, const Rect& drect,
              int rotation_deg, std::string* err) override {
        RgaWrap s = wrap_dmabuf(src);
        RgaWrap d = wrap_dmabuf(dst);
        if (!s.ok || !d.ok) {
            if (s.handle) releasebuffer_handle(s.handle);
            if (d.handle) releasebuffer_handle(d.handle);
            if (err) *err = "RGA blit: importbuffer_fd/wrapbuffer 失败";
            return false;
        }
        im_rect sr{srect.x, srect.y, srect.w, srect.h};
        im_rect dr{drect.x, drect.y, drect.w, drect.h};
        const int usage = rotation_to_usage(rotation_deg) | IM_SYNC;
        const IM_STATUS st = improcess(s.buf, d.buf, sr, dr, usage);
        releasebuffer_handle(s.handle);
        releasebuffer_handle(d.handle);
        if (st != IM_STATUS_SUCCESS) {
            if (err) *err = "RGA improcess 失败, status=" + std::to_string(static_cast<int>(st));
            return false;
        }
        return true;
    }
};

}  // namespace

std::unique_ptr<IRga> make_rga_processor() {
    return std::make_unique<RgaProcessor>();
}

}  // namespace hw
}  // namespace edgecam
