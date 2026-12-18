// SPDX-License-Identifier: MIT
// 检测框 OSD / 触摸点绘制（直接写显示缓冲的映射内存，BGRA8888）
#pragma once

#include <vector>

#include "types.h"

namespace edgecam {

struct DispBox {
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;  // 显示像素坐标
    int cls = 0;
    float conf = 0;
};

// 源帧像素坐标 -> 显示像素坐标（考虑 RGA 旋转 0/90/180/270）
DispBox detection_to_display(const Detection& d, int src_w, int src_h,
                             int disp_w, int disp_h, int rotation);

// 在显示缓冲上绘制所有检测框；touch_x/touch_y >= 0 时叠加触摸十字
void draw_overlay(DmaBuffer* disp, const std::vector<DispBox>& boxes, int touch_x, int touch_y);

}  // namespace edgecam
