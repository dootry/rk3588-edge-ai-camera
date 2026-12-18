// SPDX-License-Identifier: MIT
// 后端工厂：hw 模式组合 RK3588 的 V4L2 / MPP / RGA / DRM / RKNN / 触摸 input 实现。
// 未使用 -DEDGECAM_ENABLE_HW=1 编译时（如主机 sim 构建），本文件只提供占位实现。
#include "edgecam/backend.h"

#if defined(EDGECAM_ENABLE_HW) && EDGECAM_ENABLE_HW
#include "hw/hw_internal.h"

namespace edgecam {

bool create_hw_backend(const Config& cfg, BackendSet* out, std::string* /*err*/) {
    if (!out) return false;
    out->allocator = hw::make_dma_heap_allocator();
    out->source = hw::make_v4l2_source();
    out->decoder = hw::make_mpp_decoder();
    out->rga = hw::make_rga_processor();
    if (cfg.enable_display) {
        out->display = hw::make_drm_display();
    }
    if (cfg.enable_touch) {
        out->touch = hw::make_touch_input();
    }
    if (cfg.enable_npu) {
        const int n = cfg.npu_cores > 3 ? 3 : cfg.npu_cores;
        for (int i = 0; i < n; ++i) {
            out->npu_cores.push_back(hw::make_rknn_core());
        }
    }
    return true;
}

}  // namespace edgecam

#else

namespace edgecam {

bool create_hw_backend(const Config& /*cfg*/, BackendSet* /*out*/, std::string* err) {
    if (err) *err = "当前可执行文件未编译硬件后端，请使用 make hw 交叉编译（参考 README）";
    return false;
}

}  // namespace edgecam

#endif
