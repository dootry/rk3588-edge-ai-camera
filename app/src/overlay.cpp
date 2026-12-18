// SPDX-License-Identifier: MIT
// OSD 叠加层：把检测框与触摸点直接画到显示缓冲（BGRA8888）的映射内存上
#include "overlay.h"

#include <algorithm>
#include <cmath>

namespace edgecam {
namespace {

struct Rgb {
    uint8_t r, g, b;
};

// 8 色调色板（按类别循环），与深色画面/橙色目标对比明显
const Rgb kPalette[8] = {
    {0xFF, 0x3B, 0x30}, {0x34, 0xC7, 0x59}, {0xFF, 0xCC, 0x00}, {0x58, 0x56, 0xD6},
    {0xFF, 0x95, 0x00}, {0x00, 0xC7, 0xBE}, {0xFF, 0x2D, 0x55}, {0x64, 0xD2, 0xFF},
};

inline void put_px(DmaBuffer* d, int x, int y, Rgb c) {
    if (x < 0 || y < 0 || x >= static_cast<int>(d->width) || y >= static_cast<int>(d->height)) return;
    uint8_t* p = static_cast<uint8_t*>(d->vaddr) + static_cast<size_t>(y) * d->stride +
                 static_cast<size_t>(x) * 4;
    p[0] = c.b;
    p[1] = c.g;
    p[2] = c.r;
    p[3] = 0xFF;
}

void fill_rect(DmaBuffer* d, int x, int y, int w, int h, Rgb c) {
    int x0 = std::max(0, x);
    int y0 = std::max(0, y);
    int x1 = std::min(static_cast<int>(d->width), x + w);
    int y1 = std::min(static_cast<int>(d->height), y + h);
    for (int yy = y0; yy < y1; ++yy) {
        uint8_t* row = static_cast<uint8_t*>(d->vaddr) + static_cast<size_t>(yy) * d->stride;
        for (int xx = x0; xx < x1; ++xx) {
            uint8_t* p = row + static_cast<size_t>(xx) * 4;
            p[0] = c.b;
            p[1] = c.g;
            p[2] = c.r;
            p[3] = 0xFF;
        }
    }
}

void draw_rect(DmaBuffer* d, int x1, int y1, int x2, int y2, int t, Rgb c) {
    if (x2 < x1 || y2 < y1) return;
    fill_rect(d, x1, y1, x2 - x1 + 1, t, c);
    fill_rect(d, x1, y2 - t + 1, x2 - x1 + 1, t, c);
    fill_rect(d, x1, y1, t, y2 - y1 + 1, c);
    fill_rect(d, x2 - t + 1, y1, t, y2 - y1 + 1, c);
}

void draw_line(DmaBuffer* d, int x0, int y0, int x1, int y1, int t, Rgb c) {
    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int sx = x0 < x1 ? 1 : -1;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;
    int half = t / 2;
    while (true) {
        for (int oy = -half; oy <= half; ++oy)
            for (int ox = -half; ox <= half; ++ox) put_px(d, x0 + ox, y0 + oy, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) {
            err -= dy;
            x0 += sx;
        }
        if (e2 < dx) {
            err += dx;
            y0 += sy;
        }
    }
}

// 源帧归一化坐标 -> 显示归一化坐标（与 RGA 旋转方向一致：90 为顺时针）
void map_norm(float nx, float ny, int rot, float* dx, float* dy) {
    switch (rot) {
        case 90:
            *dx = 1.0f - ny;
            *dy = nx;
            break;
        case 180:
            *dx = 1.0f - nx;
            *dy = 1.0f - ny;
            break;
        case 270:
            *dx = ny;
            *dy = 1.0f - nx;
            break;
        default:
            *dx = nx;
            *dy = ny;
            break;
    }
}

}  // namespace

DispBox detection_to_display(const Detection& d, int src_w, int src_h,
                             int disp_w, int disp_h, int rotation) {
    DispBox out;
    if (src_w <= 0 || src_h <= 0 || disp_w <= 0 || disp_h <= 0) return out;

    auto clamp01 = [](float v) { return std::min(std::max(v, 0.0f), 1.0f); };
    const float xs[4] = {d.x1 / src_w, d.x2 / src_w, d.x2 / src_w, d.x1 / src_w};
    const float ys[4] = {d.y1 / src_h, d.y1 / src_h, d.y2 / src_h, d.y2 / src_h};

    float minx = 1e9f, miny = 1e9f, maxx = -1e9f, maxy = -1e9f;
    for (int i = 0; i < 4; ++i) {
        float dx = 0, dy = 0;
        map_norm(clamp01(xs[i]), clamp01(ys[i]), rotation, &dx, &dy);
        float px = dx * disp_w;
        float py = dy * disp_h;
        minx = std::min(minx, px);
        miny = std::min(miny, py);
        maxx = std::max(maxx, px);
        maxy = std::max(maxy, py);
    }
    out.x1 = std::max(0.0f, minx);
    out.y1 = std::max(0.0f, miny);
    out.x2 = std::min(static_cast<float>(disp_w - 1), maxx);
    out.y2 = std::min(static_cast<float>(disp_h - 1), maxy);
    out.cls = d.cls;
    out.conf = d.conf;
    return out;
}

void draw_overlay(DmaBuffer* disp, const std::vector<DispBox>& boxes, int touch_x, int touch_y) {
    if (!disp || !disp->vaddr || disp->format != PixelFormat::BGRA8888) return;

    for (const DispBox& b : boxes) {
        int x1 = static_cast<int>(std::lround(b.x1));
        int y1 = static_cast<int>(std::lround(b.y1));
        int x2 = static_cast<int>(std::lround(b.x2));
        int y2 = static_cast<int>(std::lround(b.y2));
        if (x2 - x1 < 2 || y2 - y1 < 2) continue;
        Rgb c = kPalette[((b.cls % 8) + 8) % 8];
        draw_rect(disp, x1, y1, x2, y2, 2, c);
        // 左上角加粗，便于区分方向
        fill_rect(disp, x1, y1, 8, 3, c);
        fill_rect(disp, x1, y1, 3, 8, c);
    }

    if (touch_x >= 0 && touch_y >= 0) {
        const Rgb white{0xFF, 0xFF, 0xFF};
        const int r = 12;
        draw_line(disp, touch_x - r, touch_y, touch_x + r, touch_y, 2, white);
        draw_line(disp, touch_x, touch_y - r, touch_x, touch_y + r, 2, white);
        draw_rect(disp, touch_x - 4, touch_y - 4, touch_x + 4, touch_y + 4, 2, white);
    }
}

}  // namespace edgecam
