// SPDX-License-Identifier: MIT
// sim 后端：不依赖任何 RK 硬件/SDK，在主机上跑通整条流水线，用于验证调度、letterbox、
// 后处理、OSD、缓冲池与多核并行逻辑。输出的 BMP 可直接查看画面与检测框。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "edgecam/backend.h"
#include "edgecam/buffer_pool.h"
#include "edgecam/postprocess.h"
#include "edgecam/sim_util.h"

namespace edgecam {
namespace {
using Clock = std::chrono::steady_clock;

struct RGB8 {
    uint8_t r, g, b;
};

inline uint8_t clamp_u8(int v) {
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

// ------------------------------ 分配器 ------------------------------
class SimAllocator : public IBufferAllocator {
public:
    DmaBuffer* create(uint32_t w, uint32_t h, PixelFormat fmt, int index, std::string* err) override {
        const size_t bytes = image_size(w, h, fmt);
        void* p = std::calloc(1, bytes ? bytes : 1);
        if (!p) {
            if (err) *err = "calloc 失败";
            return nullptr;
        }
        auto* b = new DmaBuffer();
        b->fd = -1;
        b->vaddr = p;
        b->size = bytes;
        b->width = w;
        b->height = h;
        b->stride = format_stride(w, fmt);
        b->vstride = h;
        b->format = fmt;
        b->index = index;
        b->name = "sim";
        return b;
    }
    void destroy(DmaBuffer* b) override {
        if (!b) return;
        std::free(b->vaddr);
        delete b;
    }
};

// ------------------------------ 采集源 ------------------------------
class SimSource : public IPacketSource {
public:
    bool open(const Config& cfg, std::string* /*err*/) override {
        fps_ = std::max(1, cfg.fps);
        max_frames_ = static_cast<uint64_t>(cfg.max_frames);
        sent_ = 0;
        eof_ = false;
        t_start_ = Clock::now();
        next_t_ = t_start_;
        return true;
    }
    bool dequeue(PacketView* pkt, int /*timeout_ms*/) override {
        if (max_frames_ > 0 && sent_ >= max_frames_) {
            eof_ = true;
            return false;
        }
        if (next_t_ > Clock::now()) std::this_thread::sleep_until(next_t_);
        const auto now = Clock::now();
        next_t_ = now + std::chrono::microseconds(1000000 / fps_);

        // 模拟一个压缩码流 NAL 包：负载仅携带 seq（SimDecoder 用 seq 生成确定性的合成图像）
        const uint32_t seq = static_cast<uint32_t>(sent_);
        pkt_buf_.assign(8, 0);
        std::memcpy(pkt_buf_.data(), &seq, sizeof(seq));

        pkt->data = pkt_buf_.data();
        pkt->size = pkt_buf_.size();
        pkt->pts_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(now - t_start_).count());
        pkt->seq = seq;
        pkt->owner = nullptr;
        ++sent_;
        return true;
    }
    void requeue(void* /*owner*/) override {}
    bool eof() const override { return eof_; }
    void close() override {}

private:
    int fps_ = 30;
    uint64_t max_frames_ = 0;
    uint64_t sent_ = 0;
    bool eof_ = false;
    Clock::time_point t_start_{};
    Clock::time_point next_t_{};
    std::vector<uint8_t> pkt_buf_;
};

// ------------------------------ 解码器 ------------------------------
class SimDecoder : public IVideoDecoder {
public:
    explicit SimDecoder(IBufferAllocator* alloc) : alloc_(alloc) {}

    bool init(const Config& cfg, std::string* err) override {
        w_ = static_cast<uint32_t>(cfg.src_w);
        h_ = static_cast<uint32_t>(cfg.src_h);
        pool_ = std::make_unique<BufferPool>(alloc_, w_, h_, PixelFormat::NV12, 4, "sim-dec-nv12");
        return pool_->init(err);
    }

    BufferPtr decode(const PacketView& pkt, uint64_t* pts_us, std::string* /*err*/) override {
        *pts_us = pkt.pts_us;
        BufferPtr b = pool_->acquire(100);
        if (!b) return nullptr;

        uint32_t seq = 0;
        if (pkt.size >= sizeof(seq) && pkt.data) std::memcpy(&seq, pkt.data, sizeof(seq));
        fill_nv12(b.get(), seq);
        return b;
    }

    void close() override { pool_.reset(); }

private:
    static void fill_y_rect(uint8_t* yp, int pitch, int x, int y, int w, int h, uint8_t val) {
        for (int yy = y; yy < y + h; ++yy) {
            if (yy < 0) continue;
            std::memset(yp + static_cast<size_t>(yy) * pitch + x, val, static_cast<size_t>(w));
        }
    }

    static void fill_uv_rect(uint8_t* uvp, int pitch, int x, int y, int w, int h, uint8_t u, uint8_t v) {
        // NV12 UV 平面：每行 pitch 字节（含 pitch/2 个 UV 对），2x2 像素共享一对 UV
        int x0 = x & ~1;
        int y0 = y & ~1;
        int x1 = (x + w + 1) & ~1;
        int y1 = (y + h + 1) & ~1;
        for (int yy = y0; yy < y1; yy += 2) {
            uint8_t* row = uvp + static_cast<size_t>(yy / 2) * pitch;
            for (int xx = x0; xx < x1; xx += 2) {
                row[xx] = u;
                row[xx + 1] = v;
            }
        }
    }

    void fill_nv12(DmaBuffer* b, uint32_t seq) const {
        const int w = static_cast<int>(b->width);
        const int h = static_cast<int>(b->height);
        const int pitch = static_cast<int>(b->stride);
        uint8_t* yp = static_cast<uint8_t*>(b->vaddr);
        uint8_t* uvp = yp + static_cast<size_t>(pitch) * b->vstride;

        // 深色背景 + 浅色边框（便于观察缩放比例与旋转方向）
        std::memset(yp, 28, static_cast<size_t>(pitch) * b->vstride);
        std::memset(uvp, 128, static_cast<size_t>(pitch) * b->vstride / 2);
        fill_y_rect(yp, pitch, 0, 0, w, 2, 96);
        fill_y_rect(yp, pitch, 0, h - 2, w, 2, 96);
        fill_y_rect(yp, pitch, 0, 0, 2, h, 96);
        fill_y_rect(yp, pitch, w - 2, 0, 2, h, 96);
        // 屏幕中心十字参考线（暗）
        fill_y_rect(yp, pitch, w / 2 - 1, 0, 2, h, 52);
        fill_y_rect(yp, pitch, 0, h / 2 - 1, w, 2, 52);

        // 移动目标（橙色）：R=255,G=170,B=40 近似 YUV(180, 40, 170)
        int rx, ry, rw, rh;
        sim_target_rect(seq, w, h, &rx, &ry, &rw, &rh);
        fill_y_rect(yp, pitch, rx, ry, rw, rh, 180);
        fill_uv_rect(uvp, pitch, rx, ry, rw, rh, 40, 170);
    }

    IBufferAllocator* alloc_;
    uint32_t w_ = 0, h_ = 0;
    std::unique_ptr<BufferPool> pool_;
};

// ------------------------------ RGA（CPU 参考实现） ------------------------------
class SimRga : public IRga {
public:
    bool open(std::string* /*err*/) override { return true; }
    void close() override {}

    bool fill(const BufferPtr& dst, const Rect& r, uint32_t rgba, std::string* err) override {
        if (!dst || !dst->vaddr) {
            if (err) *err = "fill: 无效目标缓冲";
            return false;
        }
        // 颜色按 0xAARRGGBB 解释（对灰色 0x72727272 各通道一致）
        const uint8_t red = static_cast<uint8_t>((rgba >> 16) & 0xFF);
        const uint8_t green = static_cast<uint8_t>((rgba >> 8) & 0xFF);
        const uint8_t blue = static_cast<uint8_t>(rgba & 0xFF);
        const RGB8 c{red, green, blue};
        int x0 = std::max(0, r.x), y0 = std::max(0, r.y);
        int x1 = std::min(static_cast<int>(dst->width), r.x + r.w);
        int y1 = std::min(static_cast<int>(dst->height), r.y + r.h);
        for (int y = y0; y < y1; ++y)
            for (int x = x0; x < x1; ++x) write_px(dst.get(), x, y, c);
        return true;
    }

    bool blit(const BufferPtr& src, const Rect& srect, const BufferPtr& dst, const Rect& drect,
              int rotation_deg, std::string* err) override {
        if (!src || !dst || !src->vaddr || !dst->vaddr || srect.w <= 0 || srect.h <= 0 || drect.w <= 0 ||
            drect.h <= 0) {
            if (err) *err = "blit: 无效参数";
            return false;
        }
        if (srect.x < 0 || srect.y < 0 || srect.x + srect.w > static_cast<int>(src->width) ||
            srect.y + srect.h > static_cast<int>(src->height) || drect.x < 0 || drect.y < 0 ||
            drect.x + drect.w > static_cast<int>(dst->width) || drect.y + drect.h > static_cast<int>(dst->height)) {
            if (err) *err = "blit: 矩形越界";
            return false;
        }
        if (rotation_deg != 0 && rotation_deg != 90 && rotation_deg != 180 && rotation_deg != 270) {
            if (err) *err = "blit: 旋转角仅支持 0/90/180/270";
            return false;
        }

        for (int dy = 0; dy < drect.h; ++dy) {
            const float sy_norm = (dy + 0.5f) / drect.h;
            for (int dx = 0; dx < drect.w; ++dx) {
                const float sx_norm = (dx + 0.5f) / drect.w;
                // 反向映射：目标归一化坐标 -> 源归一化坐标（与 RGA 顺时针旋转一致）
                float nx = sx_norm, ny = sy_norm;
                switch (rotation_deg) {
                    case 90:
                        nx = sy_norm;
                        ny = 1.0f - sx_norm;
                        break;
                    case 180:
                        nx = 1.0f - sx_norm;
                        ny = 1.0f - sy_norm;
                        break;
                    case 270:
                        nx = 1.0f - sy_norm;
                        ny = sx_norm;
                        break;
                    default:
                        break;
                }
                int u = srect.x + std::min(srect.w - 1, static_cast<int>(nx * srect.w));
                int v = srect.y + std::min(srect.h - 1, static_cast<int>(ny * srect.h));
                write_px(dst.get(), drect.x + dx, drect.y + dy, read_px(src.get(), u, v));
            }
        }
        return true;
    }

private:
    static RGB8 read_px(const DmaBuffer* s, int u, int v) {
        const uint8_t* base = static_cast<const uint8_t*>(s->vaddr);
        if (s->format == PixelFormat::NV12) {
            const uint8_t* yp = base;
            const uint8_t* uvp = base + static_cast<size_t>(s->stride) * s->vstride;
            const int y = yp[static_cast<size_t>(v) * s->stride + u];
            const size_t uv_off = static_cast<size_t>(v / 2) * s->stride + static_cast<size_t>(u & ~1);
            const int cb = uvp[uv_off];
            const int cr = uvp[uv_off + 1];
            // BT.601 limited range NV12 -> RGB
            const int c = y - 16;
            const int d = cb - 128;
            const int e = cr - 128;
            RGB8 out;
            out.r = clamp_u8((298 * c + 409 * e + 128) >> 8);
            out.g = clamp_u8((298 * c - 100 * d - 208 * e + 128) >> 8);
            out.b = clamp_u8((298 * c + 516 * d + 128) >> 8);
            return out;
        }
        if (s->format == PixelFormat::RGB888) {
            const uint8_t* p = base + static_cast<size_t>(v) * s->stride + static_cast<size_t>(u) * 3;
            return RGB8{p[0], p[1], p[2]};
        }
        const uint8_t* p = base + static_cast<size_t>(v) * s->stride + static_cast<size_t>(u) * 4;
        return RGB8{p[2], p[1], p[0]};
    }

    static void write_px(DmaBuffer* d, int x, int y, const RGB8& c) {
        uint8_t* base = static_cast<uint8_t*>(d->vaddr);
        if (d->format == PixelFormat::RGB888) {
            uint8_t* p = base + static_cast<size_t>(y) * d->stride + static_cast<size_t>(x) * 3;
            p[0] = c.r;
            p[1] = c.g;
            p[2] = c.b;
        } else if (d->format == PixelFormat::BGRA8888) {
            uint8_t* p = base + static_cast<size_t>(y) * d->stride + static_cast<size_t>(x) * 4;
            p[0] = c.b;
            p[1] = c.g;
            p[2] = c.r;
            p[3] = 0xFF;
        }
    }
};

// ------------------------------ 显示（保存 BMP） ------------------------------
class SimDisplay : public IDisplay {
public:
    bool open(const Config& cfg, std::string* err) override {
        w_ = static_cast<uint32_t>(cfg.disp_w);
        h_ = static_cast<uint32_t>(cfg.disp_h);
        dir_ = cfg.dump_dir.empty() ? "out" : cfg.dump_dir;
        every_ = cfg.dump_every;
        std::error_code ec;
        std::filesystem::create_directories(dir_, ec);
        if (ec) {
            if (err) *err = "创建输出目录失败: " + dir_ + " (" + ec.message() + ")";
            return false;
        }
        std::printf("[sim-display] 输出 %ux%u -> %s/ (每 %d 帧保存 BMP)\n", w_, h_, dir_.c_str(), every_);
        return true;
    }
    uint32_t width() const override { return w_; }
    uint32_t height() const override { return h_; }

    bool present(const BufferPtr& buf, std::string* /*err*/) override {
        ++count_;
        if (every_ > 0 && ((count_ - 1) % static_cast<uint64_t>(every_) == 0)) {
            char name[64];
            std::snprintf(name, sizeof(name), "frame_%05llu.bmp", static_cast<unsigned long long>(count_ - 1));
            const std::string path = dir_ + "/" + name;
            if (!write_bmp24(path, buf.get())) {
                std::fprintf(stderr, "[sim-display] 写入 %s 失败\n", path.c_str());
            }
        }
        // 模拟垂直同步耗时（约 2ms）
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        return true;
    }
    void close() override {}

private:
    static bool write_bmp24(const std::string& path, const DmaBuffer* b) {
        if (!b || !b->vaddr) return false;
        const int w = static_cast<int>(b->width);
        const int h = static_cast<int>(b->height);
        const int row = (w * 3 + 3) & ~3;
        const size_t data_size = static_cast<size_t>(row) * h;
        uint8_t hdr[54] = {0};
        hdr[0] = 'B';
        hdr[1] = 'M';
        const uint32_t fsize = static_cast<uint32_t>(54 + data_size);
        const uint32_t off = 54;
        const uint32_t bisize = 40;
        const int32_t bw = w;
        const int32_t bh = h;
        const uint16_t planes = 1, bpp = 24;
        const uint32_t img = static_cast<uint32_t>(data_size);
        std::memcpy(hdr + 2, &fsize, 4);
        std::memcpy(hdr + 10, &off, 4);
        std::memcpy(hdr + 14, &bisize, 4);
        std::memcpy(hdr + 18, &bw, 4);
        std::memcpy(hdr + 22, &bh, 4);
        std::memcpy(hdr + 26, &planes, 2);
        std::memcpy(hdr + 28, &bpp, 2);
        std::memcpy(hdr + 34, &img, 4);

        std::ofstream f(path, std::ios::binary);
        if (!f) return false;
        f.write(reinterpret_cast<const char*>(hdr), 54);
        std::vector<uint8_t> line(static_cast<size_t>(row), 0);
        for (int y = h - 1; y >= 0; --y) {
            const uint8_t* s = static_cast<const uint8_t*>(b->vaddr) + static_cast<size_t>(y) * b->stride;
            for (int x = 0; x < w; ++x) {
                // BGRA -> BGR（BMP 行按 B,G,R 存放，且底行在前）
                line[3 * x + 0] = s[4 * x + 0];
                line[3 * x + 1] = s[4 * x + 1];
                line[3 * x + 2] = s[4 * x + 2];
            }
            f.write(reinterpret_cast<const char*>(line.data()), row);
        }
        return static_cast<bool>(f);
    }

    uint32_t w_ = 0, h_ = 0;
    std::string dir_;
    int every_ = 0;
    uint64_t count_ = 0;
};

// ------------------------------ 触摸（模拟滑动） ------------------------------
class SimTouch : public ITouch {
public:
    bool open(const Config& cfg, std::string* /*err*/) override {
        w_ = cfg.disp_w;
        h_ = cfg.disp_h;
        tick_ = 0;
        return true;
    }
    void poll(std::vector<TouchPoint>* out) override {
        out->clear();
        ++tick_;
        const float a = tick_ * 0.16f;
        TouchPoint p;
        p.x = w_ / 2 + static_cast<int>(w_ * 0.22f * std::cos(a));
        p.y = h_ / 2 + static_cast<int>(h_ * 0.22f * std::sin(a));
        p.down = true;
        p.ts_ms = tick_ * 33;
        out->push_back(p);
    }
    void close() override {}

private:
    int w_ = 0, h_ = 0;
    uint64_t tick_ = 0;
};

// ------------------------------ 模拟 NPU 核 ------------------------------
class SimNpuCore : public INpuCore {
public:
    bool init(const Config& cfg, int core_index, const BufferPtr& /*input_buf*/, std::string* /*err*/) override {
        cfg_ = cfg;
        id_ = core_index;
        return true;
    }

    bool run(const BufferPtr& /*input*/, uint64_t seq, std::vector<Tensor>* outputs, double* infer_ms,
             std::string* /*err*/) override {
        const auto t0 = Clock::now();
        // 模拟每核推理耗时（各核略有差异，便于观察调度分布）
        std::this_thread::sleep_for(std::chrono::milliseconds(2 + id_ % 2));
        init_yolov5_outputs(outputs, cfg_.model_w, cfg_.model_h, cfg_.cls_num);

        const LetterboxInfo lb = compute_letterbox(cfg_.src_w, cfg_.src_h, cfg_.model_w, cfg_.model_h);
        int rx, ry, rw, rh;
        sim_target_rect(seq, cfg_.src_w, cfg_.src_h, &rx, &ry, &rw, &rh);
        // 目标 1：画面中移动的橙色块（person, class 0），P4/16 尺度（40x40）
        const float cx = (rx + rw * 0.5f) * lb.scale + lb.pad_x;
        const float cy = (ry + rh * 0.5f) * lb.scale + lb.pad_y;
        encode_yolov5_box(outputs, 1, cx, cy, rw * lb.scale, rh * lb.scale, 0, 0.90f, 1);
        // 目标 2：固定的静态小框（car 标签, class 2），P3/8 尺度（80x80）
        encode_yolov5_box(outputs, 0, 150.0f, 210.0f, 70.0f, 50.0f, 2, 0.82f, 2);

        *infer_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        return true;
    }
    void close() override {}

private:
    Config cfg_;
    int id_ = 0;
};

}  // namespace

bool create_sim_backend(const Config& cfg, BackendSet* out, std::string* /*err*/) {
    if (!out) return false;
    auto alloc = std::make_unique<SimAllocator>();
    IBufferAllocator* alloc_ptr = alloc.get();
    out->allocator = std::move(alloc);
    out->source = std::make_unique<SimSource>();
    out->decoder = std::make_unique<SimDecoder>(alloc_ptr);
    out->rga = std::make_unique<SimRga>();
    if (cfg.enable_display) out->display = std::make_unique<SimDisplay>();
    if (cfg.enable_touch) out->touch = std::make_unique<SimTouch>();
    if (cfg.enable_npu) {
        for (int i = 0; i < cfg.npu_cores; ++i) out->npu_cores.push_back(std::make_unique<SimNpuCore>());
    }
    return true;
}

}  // namespace edgecam
