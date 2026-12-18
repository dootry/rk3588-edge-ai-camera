// SPDX-License-Identifier: MIT
// 业务主流水线：采集 -> 解码 -> RGA 双路分流 -> 显示 / NPU 推理
#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "backend.h"
#include "buffer_pool.h"
#include "config.h"
#include "npu_scheduler.h"
#include "types.h"

namespace edgecam {

class Pipeline {
public:
    explicit Pipeline(const Config& cfg);
    ~Pipeline();
    Pipeline(const Pipeline&) = delete;
    Pipeline& operator=(const Pipeline&) = delete;

    bool init(std::string* err);
    int run();
    void request_stop() { stop_.store(true); }

private:
    void poll_touch();
    void on_infer(const InferResult& r);
    bool preprocess_npu(const BufferPtr& nv12, const BufferPtr& inbuf,
                        LetterboxInfo* lb, std::string* err);
    void print_stats(double elapsed_s, uint64_t frames, double disp_rga_ms, double npu_rga_ms);

    Config cfg_;
    BackendSet back_;
    std::unique_ptr<BufferPool> display_pool_;
    std::unique_ptr<NpuScheduler> sched_;
    std::vector<std::string> labels_;

    std::atomic<bool> stop_{false};

    std::mutex det_mu_;
    std::vector<Detection> last_dets_;
    int last_src_w_ = 0;
    int last_src_h_ = 0;
    uint64_t last_det_seq_ = 0;
    std::atomic<uint64_t> infer_frames_{0};
    std::mutex log_mu_;

    std::vector<TouchPoint> touch_points_;

    // 统计（仅主线程访问）
    double disp_rga_ms_sum_ = 0;
    double npu_rga_ms_sum_ = 0;
    uint64_t npu_rga_frames_ = 0;
    uint64_t frames_ = 0;
};

}  // namespace edgecam
