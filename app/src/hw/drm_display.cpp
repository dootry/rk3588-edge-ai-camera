// SPDX-License-Identifier: MIT
// DRM KMS 显示：把 RGA 输出所在的 dma-buf 通过 PRIME 导入为 DRM framebuffer，
// 使用 legacy page flip + vblank 事件完成双/三缓冲显示，全程无 CPU 拷贝。
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <unistd.h>
#include <unordered_map>

#include <drm/drm_fourcc.h>
#include <xf86drm.h>
#include <xf86drmMode.h>

#include "hw_internal.h"

namespace edgecam {
namespace hw {
namespace {

class DrmDisplay : public IDisplay {
public:
    ~DrmDisplay() override { close(); }

    bool open(const Config& cfg, std::string* err) override {
        fd_ = ::open(cfg.display_dev.c_str(), O_RDWR | O_CLOEXEC);
        if (fd_ < 0) {
            set_err(err, "open " + cfg.display_dev);
            return false;
        }
        // 如果系统中有显示服务（weston/X）持有 master，drmSetMaster 会失败；
        // 在对端已释放 master 的 bring-up 场景下可正常拿到
        if (drmSetMaster(fd_) != 0) {
            std::fprintf(stderr, "[drm] drmSetMaster 失败: %s（若系统有显示服务占用 master，翻页可能失败）\n",
                         std::strerror(errno));
        }

        drmModeRes* res = drmModeGetResources(fd_);
        if (!res) {
            set_err(err, "drmModeGetResources");
            return false;
        }
        drmModeConnector* chosen = nullptr;
        for (int i = 0; i < res->count_connectors; ++i) {
            drmModeConnector* c = drmModeGetConnector(fd_, res->connectors[i]);
            if (!c) continue;
            const bool usable = (c->connection == DRM_MODE_CONNECTED && c->count_modes > 0 && c->encoder_id != 0);
            if (!usable) {
                drmModeFreeConnector(c);
                continue;
            }
            // 优先 DSI 面板
            const bool better = !chosen || (c->connector_type == DRM_MODE_CONNECTOR_DSI &&
                                            chosen->connector_type != DRM_MODE_CONNECTOR_DSI);
            if (better) {
                if (chosen) drmModeFreeConnector(chosen);
                chosen = c;
            } else {
                drmModeFreeConnector(c);
            }
        }
        if (!chosen) {
            drmModeFreeResources(res);
            if (err) *err = "未找到已连接的显示 connector（检查 panel/DSI 驱动与设备树）";
            return false;
        }

        // 优先匹配配置的分辨率，否则取 connector 的第一个 mode
        mode_ = chosen->modes[0];
        bool matched = false;
        for (int i = 0; i < chosen->count_modes; ++i) {
            if (chosen->modes[i].hdisplay == cfg.disp_w && chosen->modes[i].vdisplay == cfg.disp_h) {
                mode_ = chosen->modes[i];
                matched = true;
                break;
            }
        }
        if (!matched) {
            std::fprintf(stderr, "[drm] 未找到 %dx%d mode，使用 connector 默认 mode %dx%d\n", cfg.disp_w,
                         cfg.disp_h, mode_.hdisplay, mode_.vdisplay);
        }
        conn_id_ = chosen->connector_id;
        if (chosen->encoder_id) {
            drmModeEncoder* enc = drmModeGetEncoder(fd_, chosen->encoder_id);
            if (enc) {
                crtc_id_ = enc->crtc_id;
                drmModeFreeEncoder(enc);
            }
        }
        if (!crtc_id_ && res->count_crtcs > 0) crtc_id_ = res->crtcs[0];
        w_ = static_cast<uint32_t>(mode_.hdisplay);
        h_ = static_cast<uint32_t>(mode_.vdisplay);
        std::printf("[drm] connector=%u mode=%ux%d@%d crtc=%u\n", conn_id_, w_, h_, mode_.vrefresh, crtc_id_);
        drmModeFreeConnector(chosen);
        drmModeFreeResources(res);

        if (w_ == 0 || h_ == 0 || crtc_id_ == 0) {
            if (err) *err = "DRM mode/crtc 无效";
            return false;
        }
        return true;
    }

    uint32_t width() const override { return w_; }
    uint32_t height() const override { return h_; }

    bool present(const BufferPtr& buf, std::string* err) override {
        if (!buf) {
            if (err) *err = "present: 空缓冲";
            return false;
        }
        if (buf->width != w_ || buf->height != h_) {
            if (err) *err = "显示缓冲尺寸与 DRM mode 不一致";
            return false;
        }
        const uint32_t fb = get_or_create_fb(buf, err);
        if (!fb) return false;

        if (!crtc_set_) {
            const int ret = drmModeSetCrtc(fd_, crtc_id_, fb, 0, 0, &conn_id_, 1, &mode_);
            if (ret != 0) {
                if (err) *err = std::string("drmModeSetCrtc: ") + std::strerror(errno);
                return false;
            }
            crtc_set_ = true;
            current_ = buf;  // 持有当前屏上缓冲，防止被缓冲池回收后立刻重写
            return true;
        }

        bool flip_done = false;
        if (drmModePageFlip(fd_, crtc_id_, fb, DRM_MODE_PAGE_FLIP_EVENT, &flip_done) != 0) {
            if (err) *err = std::string("drmModePageFlip: ") + std::strerror(errno);
            return false;
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        while (!flip_done && std::chrono::steady_clock::now() < deadline) {
            pollfd pfd{fd_, POLLIN, 0};
            const int pr = ::poll(&pfd, 1, 20);
            if (pr > 0 && (pfd.revents & POLLIN)) {
                drmEventContext ev{};
                ev.version = DRM_EVENT_CONTEXT_VERSION;
                ev.page_flip_handler = &DrmDisplay::page_flip_handler;
                drmHandleEvent(fd_, &ev);
            }
        }
        if (!flip_done) {
            if (err) *err = "等待 page flip 超时";
            return false;
        }
        current_ = buf;  // 旧帧在此释放回缓冲池（此时已不在屏上）
        return true;
    }

    void close() override {
        if (fd_ < 0) return;
        if (crtc_set_) {
            // 关闭输出后再移除 framebuffer
            drmModeSetCrtc(fd_, crtc_id_, 0, 0, 0, nullptr, 0, nullptr);
            crtc_set_ = false;
        }
        for (auto& kv : cache_) {
            drmModeRmFB(fd_, kv.second.fb_id);
            drmCloseBufferHandle(fd_, kv.second.handle);
        }
        cache_.clear();
        current_.reset();
        drmDropMaster(fd_);
        ::close(fd_);
        fd_ = -1;
    }

private:
    struct CachedFb {
        uint32_t fb_id = 0;
        uint32_t handle = 0;
    };

    static void page_flip_handler(int /*fd*/, unsigned int /*seq*/, unsigned int /*sec*/,
                                  unsigned int /*usec*/, void* data) {
        if (data) *static_cast<bool*>(data) = true;
    }

    static void set_err(std::string* err, const std::string& what) {
        if (err) *err = "DRM " + what + ": " + std::strerror(errno);
    }

    uint32_t get_or_create_fb(const BufferPtr& buf, std::string* err) {
        auto it = cache_.find(buf.get());
        if (it != cache_.end()) return it->second.fb_id;

        uint32_t handle = 0;
        if (drmPrimeFDToHandle(fd_, buf->fd, &handle) != 0) {
            if (err) *err = std::string("drmPrimeFDToHandle: ") + std::strerror(errno);
            return 0;
        }
        uint32_t handles[4] = {handle, 0, 0, 0};
        uint32_t pitches[4] = {buf->stride, 0, 0, 0};
        uint32_t offsets[4] = {0, 0, 0, 0};
        uint32_t fb_id = 0;
        const int ret = drmModeAddFB2(fd_, buf->width, buf->height, DRM_FORMAT_XRGB8888, handles, pitches,
                                      offsets, &fb_id, 0);
        if (ret != 0) {
            const int e = errno;
            drmCloseBufferHandle(fd_, handle);
            if (err) *err = std::string("drmModeAddFB2: ") + std::strerror(e);
            return 0;
        }
        cache_[buf.get()] = CachedFb{fb_id, handle};
        return fb_id;
    }

    int fd_ = -1;
    uint32_t conn_id_ = 0;
    uint32_t crtc_id_ = 0;
    uint32_t w_ = 0, h_ = 0;
    drmModeModeInfo mode_{};
    bool crtc_set_ = false;
    BufferPtr current_;  // 当前正在扫描输出的缓冲
    std::unordered_map<const DmaBuffer*, CachedFb> cache_;
};

}  // namespace

std::unique_ptr<IDisplay> make_drm_display() {
    return std::make_unique<DrmDisplay>();
}

}  // namespace hw
}  // namespace edgecam
