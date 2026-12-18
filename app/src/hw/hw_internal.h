// SPDX-License-Identifier: MIT
// 硬件后端内部工厂声明（仅在定义 EDGECAM_ENABLE_HW 时被编译进 edgecam_hw）
#pragma once

#include <memory>

#include "edgecam/backend.h"

namespace edgecam {
namespace hw {

std::unique_ptr<IBufferAllocator> make_dma_heap_allocator();
std::unique_ptr<IPacketSource> make_v4l2_source();
std::unique_ptr<IVideoDecoder> make_mpp_decoder();
std::unique_ptr<IRga> make_rga_processor();
std::unique_ptr<IDisplay> make_drm_display();
std::unique_ptr<ITouch> make_touch_input();
std::unique_ptr<INpuCore> make_rknn_core();

}  // namespace hw
}  // namespace edgecam
