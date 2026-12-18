// SPDX-License-Identifier: MIT
// 业务主流水线：
//   V4L2 采集码流 -> MPP 硬解(H.265) -> NV12 dma-buf
//        ├─ RGA: NV12 -> BGRA, 缩放 + 旋转 -> OSD -> DRM page flip
//        └─ RGA: letterbox 640x640 RGB888 -> NPU 空闲核输入缓冲 -> RKNN 多核推理 -> 后处理
#include "pipeline.h"

#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <fstream>
#include <utility>

#include "overlay.h"
#include "postprocess.h"

namespace edgecam {
namespace {
using Clock = std::chrono::steady_clock;
inline double ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}
}  // namespace

Pipeline::Pipeline(const Config& cfg) : cfg_(cfg) {}

Pipeline::~Pipeline() {
    request_stop();
    if (sched_) {
        sched_->drain_and_stop();
        sched_.reset();
    }
    // 先释放显示缓冲池（此时 allocator 仍有效），再关闭各设备
    display_pool_.reset();
    if (back_.touch) back_.touch->close();
    if (back_.display) back_.display->close();
    if (back_.rga) back_.rga->close();
    if (back_.decoder) back_.decoder->close();
    if (back_.source) back_.source->close();
}

bool Pipeline::init(std::string* err) {
    if (cfg_.mode == "sim") {
        if (!create_sim_backend(cfg_, &back_, err)) return false;
    } else {
        if (!create_hw_backend(cfg_, &back_, err)) return false;
    }
    if (!back_.allocator || !back_.source || !back_.decoder || !back_.rga) {
        if (err) *err = "后端组件不完整";
        return false;
    }
    if (!cfg_.enable_display) back_.display.reset();
    if (!cfg_.enable_touch) back_.touch.reset();
    if (!back_.display && !cfg_.enable_npu) {
        if (err) *err = "显示与 NPU 均被关闭，无可执行流水线";
        return false;
    }

    if (!back_.source->open(cfg_, err)) return false;
    if (!back_.decoder->init(cfg_, err)) return false;
    if (!back_.rga->open(err)) return false;
    if (back_.display && !back_.display->open(cfg_, err)) return false;
    if (back_.touch) {
        if (!back_.touch->open(cfg_, err)) {
            std::fprintf(stderr, "[touch] 打开失败，忽略触摸输入: %s\n", err ? err->c_str() : "");
            back_.touch.reset();
        }
    }

    // 类别标签（仅用于日志显示，缺失不致命）
    {
        std::ifstream f(cfg_.labels_path);
        std::string line;
        while (std::getline(f, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (!line.empty()) labels_.push_back(line);
        }
        if (labels_.empty()) {
            std::fprintf(stderr, "[app] 未能读取标签文件 %s（日志将仅显示类别编号）\n", cfg_.labels_path.c_str());
        }
    }

    // 显示缓冲池：尺寸取实际显示模式（hw 下由 DRM 决定；sim 下为 cfg 配置值）
    if (back_.display) {
        display_pool_ = std::make_unique<BufferPool>(back_.allocator.get(), back_.display->width(),
                                                     back_.display->height(), PixelFormat::BGRA8888, 3,
                                                     "display");
        if (!display_pool_->init(err)) return false;
    }

    // NPU 多核调度器
    if (cfg_.enable_npu) {
        sched_ = std::make_unique<NpuScheduler>(cfg_, std::move(back_.npu_cores), back_.allocator.get());
        if (!sched_->start(err)) return false;
    }

    std::printf("[app] mode=%s source=%s codec=%s npu_cores=%d display=%s rotation=%d conf=%.2f iou=%.2f\n",
                cfg_.mode.c_str(), cfg_.source.c_str(), cfg_.codec == Codec::HEVC ? "hevc" : "h264",
                cfg_.enable_npu ? cfg_.npu_cores : 0,
                back_.display ? (std::to_string(back_.display->width()) + "x" +
                                 std::to_string(back_.display->height())).c_str()
                              : "off",
                cfg_.rotation, cfg_.conf_thres, cfg_.iou_thres);
    std::fflush(stdout);
    return true;
}

void Pipeline::poll_touch() {
    if (!back_.touch) return;
    std::vector<TouchPoint> pts;
    back_.touch->poll(&pts);
    touch_points_.swap(pts);
}

bool Pipeline::preprocess_npu(const BufferPtr& nv12, const BufferPtr& inbuf,
                              LetterboxInfo* lb, std::string* err) {
    *lb = compute_letterbox(static_cast<int>(nv12->width), static_cast<int>(nv12->height),
                            cfg_.model_w, cfg_.model_h);
    // 1) RGA 用 114 灰填充整张 640x640 输入（letterbox 边界）
    const Rect full{0, 0, cfg_.model_w, cfg_.model_h};
    if (!back_.rga->fill(inbuf, full, 0x72727272u, err)) return false;
    // 2) RGA 把 NV12 缩放 + CSC 成 RGB888 写入中间区域（写入的是该核独占的 dma-buf）
    const Rect srect{0, 0, static_cast<int>(nv12->width), static_cast<int>(nv12->height)};
    const Rect drect{lb->pad_x, lb->pad_y, lb->resized_w, lb->resized_h};
    if (!back_.rga->blit(nv12, srect, inbuf, drect, 0, err)) return false;
    return true;
}

void Pipeline::on_infer(const InferResult& r) {
    ++infer_frames_;
    {
        std::lock_guard<std::mutex> lk(det_mu_);
        if (r.seq >= last_det_seq_) {
            last_det_seq_ = r.seq;
            last_dets_ = r.dets;
            last_src_w_ = r.src_w;
            last_src_h_ = r.src_h;
        }
    }
    if (r.dets.empty()) return;

    std::lock_guard<std::mutex> lk(log_mu_);
    std::printf("[infer] seq=%" PRIu64 " core=%d dets=%zu infer=%.2fms post=%.2fms\n", r.seq, r.core_id,
                r.dets.size(), r.infer_ms, r.post_ms);
    int shown = 0;
    for (const auto& d : r.dets) {
        if (shown++ >= 3) break;
        const char* name = (d.cls >= 0 && d.cls < static_cast<int>(labels_.size())) ? labels_[d.cls].c_str() : "?";
        std::printf("        #%d %-14s conf=%.2f box=[%.0f,%.0f,%.0f,%.0f]\n", d.cls, name, d.conf, d.x1, d.y1,
                    d.x2, d.y2);
    }
    std::fflush(stdout);
}

int Pipeline::run() {
    const auto t_start = Clock::now();
    const int disp_w = back_.display ? static_cast<int>(back_.display->width()) : cfg_.disp_w;
    const int disp_h = back_.display ? static_cast<int>(back_.display->height()) : cfg_.disp_h;
    const uint64_t max_frames = cfg_.max_frames > 0 ? static_cast<uint64_t>(cfg_.max_frames) : UINT64_MAX;
    uint64_t last_bench_frames = 0;
    auto last_bench_t = t_start;

    while (!stop_.load() && frames_ < max_frames) {
        poll_touch();

        PacketView pkt;
        if (!back_.source->dequeue(&pkt, 100)) {
            if (back_.source->eof()) break;
            continue;
        }
        uint64_t pts = pkt.pts_us;
        std::string err;
        BufferPtr nv12 = back_.decoder->decode(pkt, &pts, &err);
        back_.source->requeue(pkt.owner);
        if (!nv12) {
            std::fprintf(stderr, "[dec] 解码失败: %s\n", err.c_str());
            continue;
        }
        const uint64_t seq = frames_;

        // ---------------- 显示分支 ----------------
        if (back_.display) {
            BufferPtr disp = display_pool_->acquire(200);
            if (disp) {
                const auto t0 = Clock::now();
                const Rect srect{0, 0, static_cast<int>(nv12->width), static_cast<int>(nv12->height)};
                const Rect drect{0, 0, disp_w, disp_h};
                if (back_.rga->blit(nv12, srect, disp, drect, cfg_.rotation, &err)) {
                    std::vector<Detection> dets;
                    int sw = 0, sh = 0;
                    {
                        std::lock_guard<std::mutex> lk(det_mu_);
                        dets = last_dets_;
                        sw = last_src_w_;
                        sh = last_src_h_;
                    }
                    std::vector<DispBox> boxes;
                    boxes.reserve(dets.size());
                    for (const auto& d : dets) {
                        boxes.push_back(detection_to_display(d, sw, sh, disp_w, disp_h, cfg_.rotation));
                    }
                    int tx = -1, ty = -1;
                    if (!touch_points_.empty() && touch_points_[0].down) {
                        tx = touch_points_[0].x;
                        ty = touch_points_[0].y;
                    }
                    draw_overlay(disp.get(), boxes, tx, ty);
                    disp_rga_ms_sum_ += ms_since(t0);
                    if (!back_.display->present(disp, &err)) {
                        std::fprintf(stderr, "[display] present 失败: %s\n", err.c_str());
                    }
                } else {
                    std::fprintf(stderr, "[rga/display] %s\n", err.c_str());
                }
            } else {
                std::fprintf(stderr, "[display] 显示缓冲池耗尽，丢弃显示帧\n");
            }
        }

        // ---------------- NPU 分支 ----------------
        if (sched_) {
            int slot = -1;
            BufferPtr inbuf;
            if (sched_->acquire_slot(200, &slot, &inbuf)) {
                const auto t0 = Clock::now();
                LetterboxInfo lb;
                if (preprocess_npu(nv12, inbuf, &lb, &err)) {
                    npu_rga_ms_sum_ += ms_since(t0);
                    ++npu_rga_frames_;
                    // RGA 已把结果写入该核独占的输入 dma-buf；提交后由 worker 在该核上推理
                    sched_->submit(slot, seq, pts, lb, [this](const InferResult& r) { on_infer(r); });
                } else {
                    sched_->cancel_slot(slot);
                    std::fprintf(stderr, "[rga/npu] %s\n", err.c_str());
                }
            } else {
                std::fprintf(stderr, "[npu] 等待空闲 NPU 核超时，跳过本帧推理\n");
            }
        }

        ++frames_;

        if (cfg_.bench) {
            const double dt = std::chrono::duration<double>(Clock::now() - last_bench_t).count();
            if (dt >= 2.0) {
                const double fps = static_cast<double>(frames_ - last_bench_frames) / dt;
                std::printf("[stat] frame=%" PRIu64 " inst_fps=%.1f\n", frames_, fps);
                std::fflush(stdout);
                last_bench_frames = frames_;
                last_bench_t = Clock::now();
            }
        }
    }

    if (sched_) sched_->drain_and_stop();
    const double elapsed = std::chrono::duration<double>(Clock::now() - t_start).count();
    print_stats(elapsed, frames_, 0, 0);
    return 0;
}

void Pipeline::print_stats(double elapsed_s, uint64_t frames, double /*disp_rga_ms*/, double /*npu_rga_ms*/) {
    const double fps = elapsed_s > 0 ? static_cast<double>(frames) / elapsed_s : 0;
    std::printf("\n========== edgecam 运行汇总 (mode=%s) ==========\n", cfg_.mode.c_str());
    std::printf("处理帧数         : %" PRIu64 "\n", frames);
    std::printf("总耗时 / 平均帧率: %.2f s / %.1f fps\n", elapsed_s, fps);
    if (frames > 0) {
        std::printf("RGA 显示分支     : %.2f ms/帧 (NV12 -> BGRA, 缩放+旋转)\n", disp_rga_ms_sum_ / frames);
        if (npu_rga_frames_ > 0) {
            std::printf("RGA NPU 预处理   : %.2f ms/帧 (letterbox %dx%d RGB888)\n", npu_rga_ms_sum_ / npu_rga_frames_,
                        cfg_.model_w, cfg_.model_h);
        }
    }
    if (sched_) {
        const SchedulerStats st = sched_->stats();
        std::printf("NPU 完成推理帧数 : %" PRIu64 "\n", st.frames);
        std::printf("NPU 各核处理帧数 :");
        for (size_t i = 0; i < st.per_core.size(); ++i) {
            std::printf(" core%zu=%" PRIu64, i, st.per_core[i]);
        }
        std::printf("\n");
        if (st.frames > 0) {
            std::printf("NPU 平均耗时     : infer %.2f ms/帧, 后处理 %.2f ms/帧\n",
                        st.total_infer_ms / static_cast<double>(st.frames),
                        st.total_post_ms / static_cast<double>(st.frames));
        }
    }
    if (cfg_.mode == "sim") {
        std::printf("sim BMP 输出目录 : %s (每 %d 帧保存一张)\n", cfg_.dump_dir.c_str(), cfg_.dump_every);
    }
    std::printf("===============================================\n");
    std::fflush(stdout);
}

}  // namespace edgecam
