// SPDX-License-Identifier: MIT
// RKNN 单核推理引擎：
//   - 每个实例加载一份 .rknn 模型，并通过 rknn_set_core_mask 绑定到 NPU core0/1/2；
//   - 输入为 RGA 写入的 640x640 RGB888 dma-buf：用 rknn_create_mem_from_fd 导入，
//     rknn_set_io_mem 绑定后 rknn_run 直接从该 dma-buf 取数，无 CPU 拷贝；
//   - 输出用 rknn_outputs_get(want_float=1) 取 float32（对 int8 量化模型自动反量化）。
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "hw_internal.h"

#include "rknn_api.h"

namespace edgecam {
namespace hw {
namespace {

using Clock = std::chrono::steady_clock;

bool read_file(const std::string& path, std::vector<uint8_t>* out, std::string* err) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        if (err) *err = "无法打开模型文件: " + path;
        return false;
    }
    const std::streamsize n = f.tellg();
    if (n <= 0) {
        if (err) *err = "模型文件为空: " + path;
        return false;
    }
    out->resize(static_cast<size_t>(n));
    f.seekg(0, std::ios::beg);
    if (!f.read(reinterpret_cast<char*>(out->data()), n)) {
        if (err) *err = "读取模型文件失败: " + path;
        return false;
    }
    return true;
}

class RknnCore : public INpuCore {
public:
    ~RknnCore() override { close(); }

    bool init(const Config& cfg, int core_index, const BufferPtr& input_buf, std::string* err) override {
        if (!input_buf || input_buf->fd < 0) {
            if (err) *err = "RKNN 输入必须是有效的 dma-buf";
            return false;
        }
        std::vector<uint8_t> model;
        if (!read_file(cfg.model_path, &model, err)) return false;

        int ret = rknn_init(&ctx_, model.data(), static_cast<uint32_t>(model.size()), 0, nullptr);
        if (ret != RKNN_SUCC) {
            if (err) *err = "rknn_init 失败, ret=" + std::to_string(ret);
            return false;
        }
        inited_ = true;

        // 绑定到指定 NPU 核：三个核心各自一个 context，实现按帧并行调度
        static const rknn_core_mask kMasks[3] = {RKNN_NPU_CORE_0, RKNN_NPU_CORE_1, RKNN_NPU_CORE_2};
        const rknn_core_mask mask = (core_index >= 0 && core_index < 3) ? kMasks[core_index] : RKNN_NPU_CORE_AUTO;
        ret = rknn_set_core_mask(ctx_, mask);
        if (ret != RKNN_SUCC) {
            if (err) {
                *err = "rknn_set_core_mask 失败, ret=" + std::to_string(ret) +
                       "（需要 RKNN Runtime >= 1.5.0 且驱动支持）";
            }
            return false;
        }

        rknn_input_output_num io_num{};
        ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
        if (ret != RKNN_SUCC || io_num.n_input != 1 || io_num.n_output == 0) {
            if (err) *err = "rknn_query(IN_OUT_NUM) 失败或模型输入数量不为 1";
            return false;
        }
        n_outputs_ = static_cast<int>(io_num.n_output);

        rknn_tensor_attr in_attr{};
        in_attr.index = 0;
        ret = rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &in_attr, sizeof(in_attr));
        if (ret != RKNN_SUCC) {
            if (err) *err = "rknn_query(INPUT_ATTR) 失败";
            return false;
        }
        const uint32_t expect_size = static_cast<uint32_t>(cfg.model_w) * cfg.model_h * 3;
        if (in_attr.size != expect_size) {
            std::fprintf(stderr,
                         "[rknn] 注意: 模型输入 size=%u，期望 %u（%dx%dx3）；请确认模型与 --model-w/h 一致\n",
                         in_attr.size, expect_size, cfg.model_w, cfg.model_h);
        }

        // 关键零拷贝：把 RGA 输出所在的 dma-buf 直接注册为 RKNN 输入 tensor 内存
        in_mem_ = rknn_create_mem_from_fd(ctx_, input_buf->fd, input_buf->vaddr, in_attr.size, 0);
        if (!in_mem_) {
            if (err) *err = "rknn_create_mem_from_fd 失败（需 RKNN Runtime >= 1.5.0）";
            return false;
        }
        ret = rknn_set_io_mem(ctx_, in_mem_, &in_attr);
        if (ret != RKNN_SUCC) {
            if (err) *err = "rknn_set_io_mem 失败, ret=" + std::to_string(ret);
            return false;
        }

        out_attrs_.assign(static_cast<size_t>(n_outputs_), rknn_tensor_attr{});
        for (int i = 0; i < n_outputs_; ++i) {
            out_attrs_[i].index = static_cast<uint32_t>(i);
            ret = rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &out_attrs_[i], sizeof(rknn_tensor_attr));
            if (ret != RKNN_SUCC) {
                if (err) *err = "rknn_query(OUTPUT_ATTR) 失败, index=" + std::to_string(i);
                return false;
            }
            std::string dims;
            for (uint32_t d = 0; d < out_attrs_[i].n_dims; ++d) {
                dims += (d ? "x" : "") + std::to_string(out_attrs_[i].dims[d]);
            }
            std::printf("[rknn] core%d input=%ux%ux%u type=%d fmt=%d | out[%d] dims=%s\n", core_index,
                        cfg.model_w, cfg.model_h, 3, static_cast<int>(in_attr.type),
                        static_cast<int>(in_attr.fmt), i, dims.c_str());
        }
        core_ = core_index;
        return true;
    }

    bool run(const BufferPtr& /*input*/, uint64_t /*seq*/, std::vector<Tensor>* outputs, double* infer_ms,
             std::string* err) override {
        if (!inited_) {
            if (err) *err = "RKNN 未初始化";
            return false;
        }
        const auto t0 = Clock::now();
        int ret = rknn_run(ctx_, nullptr);
        if (ret != RKNN_SUCC) {
            if (err) *err = "rknn_run 失败, ret=" + std::to_string(ret);
            return false;
        }
        std::vector<rknn_output> outs(static_cast<size_t>(n_outputs_));
        for (auto& o : outs) {
            std::memset(&o, 0, sizeof(o));
            o.want_float = 1;  // 统一拿 float32（int8 量化模型自动反量化）
            o.is_prealloc = 0;
        }
        ret = rknn_outputs_get(ctx_, static_cast<uint32_t>(n_outputs_), outs.data(), nullptr);
        if (ret != RKNN_SUCC) {
            if (err) *err = "rknn_outputs_get 失败, ret=" + std::to_string(ret);
            return false;
        }
        outputs->assign(static_cast<size_t>(n_outputs_), Tensor{});
        for (int i = 0; i < n_outputs_; ++i) {
            Tensor& t = (*outputs)[i];
            const rknn_tensor_attr& a = out_attrs_[i];
            t.dims.assign(a.dims, a.dims + a.n_dims);
            const size_t n = a.n_elems;
            t.data.assign(n, 0.0f);
            if (outs[i].buf && outs[i].size >= n * sizeof(float)) {
                std::memcpy(t.data.data(), outs[i].buf, n * sizeof(float));
            } else {
                std::fprintf(stderr, "[rknn] core%d out[%d] 数据大小异常: buf=%p size=%u expect=%zu\n", core_,
                             i, outs[i].buf, outs[i].size, n * sizeof(float));
            }
        }
        rknn_outputs_release(ctx_, static_cast<uint32_t>(n_outputs_), outs.data());
        *infer_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        return true;
    }

    void close() override {
        if (ctx_) {
            if (in_mem_) {
                rknn_destroy_mem(ctx_, in_mem_);
                in_mem_ = nullptr;
            }
            rknn_destroy(ctx_);
            ctx_ = 0;
        }
        inited_ = false;
    }

private:
    rknn_context ctx_ = 0;
    rknn_tensor_mem* in_mem_ = nullptr;
    std::vector<rknn_tensor_attr> out_attrs_;
    int n_outputs_ = 0;
    int core_ = -1;
    bool inited_ = false;
};

}  // namespace

std::unique_ptr<INpuCore> make_rknn_core() {
    return std::make_unique<RknnCore>();
}

}  // namespace hw
}  // namespace edgecam
