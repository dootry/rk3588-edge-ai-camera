// SPDX-License-Identifier: MIT
// 引用计数缓冲池：acquire() 返回 shared_ptr，最后一个引用释放时自动归还池中
#pragma once

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "types.h"

namespace edgecam {

// 缓冲分配后端抽象：hw 用 dma-heap，sim 用 malloc
class IBufferAllocator {
public:
    virtual ~IBufferAllocator() = default;
    virtual DmaBuffer* create(uint32_t w, uint32_t h, PixelFormat fmt, int index, std::string* err) = 0;
    virtual void destroy(DmaBuffer* b) = 0;
};

class BufferPool {
public:
    BufferPool(IBufferAllocator* alloc, uint32_t w, uint32_t h, PixelFormat fmt, int count, std::string name);
    ~BufferPool();
    BufferPool(const BufferPool&) = delete;
    BufferPool& operator=(const BufferPool&) = delete;

    bool init(std::string* err);
    BufferPtr acquire(int timeout_ms = 100);
    void close();
    int free_count() const;

    uint32_t width() const { return w_; }
    uint32_t height() const { return h_; }
    PixelFormat format() const { return fmt_; }

private:
    struct Core;
    std::shared_ptr<Core> core_;
    uint32_t w_, h_;
    PixelFormat fmt_;
    int count_;
    std::string name_;
};

}  // namespace edgecam
