// SPDX-License-Identifier: MIT
// 平台后端接口：sim（主机验证）与 hw（RK3588）实现同一套抽象
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "buffer_pool.h"
#include "config.h"
#include "types.h"

namespace edgecam {

// 采集源：V4L2 节点 / sim 码流发生器
class IPacketSource {
public:
    virtual ~IPacketSource() = default;
    virtual bool open(const Config& cfg, std::string* err) = 0;
    virtual bool dequeue(PacketView* pkt, int timeout_ms) = 0;
    virtual void requeue(void* owner) = 0;
    virtual bool eof() const = 0;
    virtual void close() = 0;
};

// 解码器：RKMPP 硬件解码（H.265/H.264 -> NV12 dma-buf）
class IVideoDecoder {
public:
    virtual ~IVideoDecoder() = default;
    virtual bool init(const Config& cfg, std::string* err) = 0;
    // 成功返回 NV12 BufferPtr；pts_us 可被解码器更新为实际显示时间戳
    virtual BufferPtr decode(const PacketView& pkt, uint64_t* pts_us, std::string* err) = 0;
    virtual void close() = 0;
};

// RGA：填充（letterbox 底色）、CSC + 缩放 + 旋转
class IRga {
public:
    virtual ~IRga() = default;
    virtual bool open(std::string* err) = 0;
    virtual bool fill(const BufferPtr& dst, const Rect& rect, uint32_t rgba, std::string* err) = 0;
    // 将 src 的 src_rect 区域旋转/缩放/转换格式后写入 dst 的 dst_rect 区域
    virtual bool blit(const BufferPtr& src, const Rect& src_rect,
                      const BufferPtr& dst, const Rect& dst_rect,
                      int rotation_deg, std::string* err) = 0;
    virtual void close() = 0;
};

// 显示：DRM KMS + PRIME 导入，或 sim BMP 保存
class IDisplay {
public:
    virtual ~IDisplay() = default;
    virtual bool open(const Config& cfg, std::string* err) = 0;
    virtual uint32_t width() const = 0;
    virtual uint32_t height() const = 0;
    // 同步提交一帧（内部等待 page flip 完成，缓冲由调用方引用计数管理）
    virtual bool present(const BufferPtr& buf, std::string* err) = 0;
    virtual void close() = 0;
};

// 触摸：input 子系统事件解析 + /etc/pointercal 标定映射
class ITouch {
public:
    virtual ~ITouch() = default;
    virtual bool open(const Config& cfg, std::string* err) = 0;
    // 读取当前所有按下的触摸点（非阻塞），覆盖写入 out
    virtual void poll(std::vector<TouchPoint>* out) = 0;
    virtual void close() = 0;
};

// 单个 NPU 核上的推理引擎封装（一个 RKNN context 绑定一个核）
class INpuCore {
public:
    virtual ~INpuCore() = default;
    // input_buf 为该核独占的 640x640 RGB888 dma-buf（输入零拷贝目标）
    virtual bool init(const Config& cfg, int core_index, const BufferPtr& input_buf, std::string* err) = 0;
    // 用 input_buf 内存执行一次推理，输出 float 张量；seq 供 sim 生成可控的合成检测
    virtual bool run(const BufferPtr& input, uint64_t seq, std::vector<Tensor>* outputs,
                     double* infer_ms, std::string* err) = 0;
    virtual void close() = 0;
};

struct BackendSet {
    std::unique_ptr<IPacketSource> source;
    std::unique_ptr<IVideoDecoder> decoder;
    std::unique_ptr<IRga> rga;
    std::unique_ptr<IDisplay> display;
    std::unique_ptr<ITouch> touch;
    std::vector<std::unique_ptr<INpuCore>> npu_cores;
    std::unique_ptr<IBufferAllocator> allocator;
};

bool create_sim_backend(const Config& cfg, BackendSet* out, std::string* err);
bool create_hw_backend(const Config& cfg, BackendSet* out, std::string* err);

}  // namespace edgecam
