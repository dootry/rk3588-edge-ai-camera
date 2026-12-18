// SPDX-License-Identifier: MIT
// NPU 多核按帧调度器：每个核 = 独立 RKNN context + 独占输入 dma-buf + worker 线程
#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "backend.h"
#include "config.h"
#include "types.h"

namespace edgecam {

struct SchedulerStats {
    uint64_t frames = 0;
    double total_infer_ms = 0;
    double total_post_ms = 0;
    std::vector<uint64_t> per_core;
};

class NpuScheduler {
public:
    NpuScheduler(const Config& cfg, std::vector<std::unique_ptr<INpuCore>> cores, IBufferAllocator* alloc);
    ~NpuScheduler();
    NpuScheduler(const NpuScheduler&) = delete;
    NpuScheduler& operator=(const NpuScheduler&) = delete;

    // 分配每核输入缓冲（640x640 RGB888）并初始化各核推理引擎、启动 worker
    bool start(std::string* err);

    // 阻塞直到某核空闲（或其上一帧推理完成），返回核号与该核独占输入缓冲
    bool acquire_slot(int timeout_ms, int* slot, BufferPtr* input);
    // RGA 预处理失败时归还槽位（不提交任务）
    void cancel_slot(int slot);
    // 提交一帧：slot 在回调完成后自动归还
    void submit(int slot, uint64_t seq, uint64_t pts_us, const LetterboxInfo& lb,
                std::function<void(const InferResult&)> cb);
    // 等待所有在途任务完成并停止 worker
    void drain_and_stop();
    SchedulerStats stats() const;

private:
    struct Job {
        uint64_t seq = 0;
        uint64_t pts_us = 0;
        LetterboxInfo lb;
        std::function<void(const InferResult&)> cb;
    };
    struct Worker {
        int id = 0;
        std::unique_ptr<INpuCore> core;
        BufferPtr input;
        std::thread th;
        std::mutex m;
        std::condition_variable cv;
        std::deque<Job> q;
        bool stop = false;
    };

    void worker_loop(Worker* w);

    Config cfg_;
    IBufferAllocator* alloc_;
    std::vector<std::unique_ptr<Worker>> workers_;
    std::vector<BufferPtr> inputs_;

    mutable std::mutex slot_m_;
    std::condition_variable slot_cv_;
    std::vector<bool> busy_;
    size_t rr_ = 0;  // 轮询游标：从上次使用的下一个核开始找空闲核
    bool shutting_down_ = false;
    bool started_ = false;
    bool stopped_ = false;

    mutable std::mutex stats_m_;
    uint64_t total_frames_ = 0;
    double total_infer_ms_ = 0;
    double total_post_ms_ = 0;
    std::vector<uint64_t> per_core_frames_;
};

}  // namespace edgecam
