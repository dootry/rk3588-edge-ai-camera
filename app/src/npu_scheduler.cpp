// SPDX-License-Identifier: MIT
// NPU 多核按帧调度：每个核独立 context + 独占输入缓冲 + 独立 worker 线程。
// 调度粒度为一帧：空闲核认领一帧，RGA 写入该核输入缓冲后提交，推理与后处理在 worker 中完成。
#include "npu_scheduler.h"

#include <chrono>
#include <cstdio>
#include <utility>

#include "postprocess.h"

namespace edgecam {

NpuScheduler::NpuScheduler(const Config& cfg, std::vector<std::unique_ptr<INpuCore>> cores,
                           IBufferAllocator* alloc)
    : cfg_(cfg), alloc_(alloc) {
    for (size_t i = 0; i < cores.size(); ++i) {
        auto w = std::make_unique<Worker>();
        w->id = static_cast<int>(i);
        w->core = std::move(cores[i]);
        workers_.push_back(std::move(w));
    }
    busy_.assign(workers_.size(), false);
    per_core_frames_.assign(workers_.size(), 0);
}

NpuScheduler::~NpuScheduler() {
    drain_and_stop();
}

bool NpuScheduler::start(std::string* err) {
    if (started_) return true;
    if (workers_.empty()) {
        if (err) *err = "NpuScheduler: 没有可用的 NPU core";
        return false;
    }
    if (!alloc_) {
        if (err) *err = "NpuScheduler: null allocator";
        return false;
    }
    for (auto& w : workers_) {
        std::string e;
        DmaBuffer* raw = alloc_->create(static_cast<uint32_t>(cfg_.model_w),
                                        static_cast<uint32_t>(cfg_.model_h),
                                        PixelFormat::RGB888, w->id, &e);
        if (!raw) {
            if (err) *err = "分配 NPU 输入缓冲[" + std::to_string(w->id) + "]失败: " + e;
            return false;
        }
        raw->name = "npu-input-" + std::to_string(w->id);
        IBufferAllocator* a = alloc_;
        w->input = BufferPtr(raw, [a](DmaBuffer* b) { a->destroy(b); });
        if (!w->core || !w->core->init(cfg_, w->id, w->input, &e)) {
            if (err) *err = "初始化 NPU core " + std::to_string(w->id) + " 失败: " + e;
            return false;
        }
    }
    for (auto& w : workers_) {
        w->th = std::thread(&NpuScheduler::worker_loop, this, w.get());
    }
    started_ = true;
    return true;
}

bool NpuScheduler::acquire_slot(int timeout_ms, int* slot, BufferPtr* input) {
    std::unique_lock<std::mutex> lk(slot_m_);
    auto pred = [this] {
        if (shutting_down_) return true;
        for (bool b : busy_) {
            if (!b) return true;
        }
        return false;
    };
    if (timeout_ms < 0) {
        slot_cv_.wait(lk, pred);
    } else {
        slot_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), pred);
    }
    if (shutting_down_) return false;
    const size_t n = busy_.size();
    for (size_t k = 0; k < n; ++k) {
        const size_t i = (rr_ + k) % n;
        if (!busy_[i]) {
            busy_[i] = true;
            rr_ = (i + 1) % n;  // 下次从下一个核开始，按帧轮询实现三核均衡
            if (slot) *slot = static_cast<int>(i);
            if (input) *input = workers_[i]->input;
            return true;
        }
    }
    return false;
}

void NpuScheduler::cancel_slot(int slot) {
    if (slot < 0 || slot >= static_cast<int>(busy_.size())) return;
    {
        std::lock_guard<std::mutex> lk(slot_m_);
        busy_[slot] = false;
    }
    slot_cv_.notify_all();
}

void NpuScheduler::submit(int slot, uint64_t seq, uint64_t pts_us, const LetterboxInfo& lb,
                          std::function<void(const InferResult&)> cb) {
    if (slot < 0 || slot >= static_cast<int>(workers_.size())) return;
    Worker* w = workers_[slot].get();
    {
        std::lock_guard<std::mutex> lk(w->m);
        Job job;
        job.seq = seq;
        job.pts_us = pts_us;
        job.lb = lb;
        job.cb = std::move(cb);
        w->q.push_back(std::move(job));
    }
    w->cv.notify_one();
}

void NpuScheduler::worker_loop(Worker* w) {
    for (;;) {
        Job job;
        {
            std::unique_lock<std::mutex> lk(w->m);
            w->cv.wait(lk, [w] { return w->stop || !w->q.empty(); });
            if (w->q.empty()) {
                if (w->stop) return;
                continue;
            }
            job = std::move(w->q.front());
            w->q.pop_front();
        }

        InferResult res;
        res.seq = job.seq;
        res.pts_us = job.pts_us;
        res.core_id = w->id;
        res.src_w = job.lb.src_w;
        res.src_h = job.lb.src_h;

        std::vector<Tensor> outputs;
        std::string e;
        const auto t0 = std::chrono::steady_clock::now();
        const bool ok = w->core && w->core->run(w->input, job.seq, &outputs, &res.infer_ms, &e);
        if (ok) {
            res.dets = postprocess_yolov5(outputs, cfg_, job.lb);
        } else {
            std::fprintf(stderr, "[npu] core%d 推理失败: %s\n", w->id, e.c_str());
            res.infer_ms = 0;
        }
        const double total_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        res.post_ms = total_ms - res.infer_ms;
        if (res.post_ms < 0) res.post_ms = 0;

        {
            std::lock_guard<std::mutex> lk(stats_m_);
            ++total_frames_;
            total_infer_ms_ += res.infer_ms;
            total_post_ms_ += res.post_ms;
            per_core_frames_[w->id]++;
        }

        if (job.cb) job.cb(res);

        {
            std::lock_guard<std::mutex> lk(slot_m_);
            busy_[w->id] = false;
        }
        slot_cv_.notify_all();
    }
}

void NpuScheduler::drain_and_stop() {
    if (!started_ || stopped_) return;
    {
        std::unique_lock<std::mutex> lk(slot_m_);
        slot_cv_.wait(lk, [this] {
            for (bool b : busy_) {
                if (b) return false;
            }
            return true;
        });
        shutting_down_ = true;
    }
    for (auto& w : workers_) {
        {
            std::lock_guard<std::mutex> lk(w->m);
            w->stop = true;
        }
        w->cv.notify_all();
    }
    for (auto& w : workers_) {
        if (w->th.joinable()) w->th.join();
    }
    for (auto& w : workers_) {
        if (w->core) w->core->close();
    }
    stopped_ = true;
}

SchedulerStats NpuScheduler::stats() const {
    SchedulerStats s;
    std::lock_guard<std::mutex> lk(stats_m_);
    s.frames = total_frames_;
    s.total_infer_ms = total_infer_ms_;
    s.total_post_ms = total_post_ms_;
    s.per_core = per_core_frames_;
    return s;
}

}  // namespace edgecam
