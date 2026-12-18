// SPDX-License-Identifier: MIT
#include "buffer_pool.h"

#include <chrono>
#include <utility>

namespace edgecam {

struct BufferPool::Core {
    IBufferAllocator* alloc = nullptr;
    std::mutex m;
    std::condition_variable cv;
    std::vector<DmaBuffer*> owned;
    std::vector<DmaBuffer*> free_list;
    bool closed = false;

    ~Core() {
        for (DmaBuffer* b : owned) {
            if (b) alloc->destroy(b);
        }
    }

    void give_back(DmaBuffer* b) {
        std::lock_guard<std::mutex> lk(m);
        free_list.push_back(b);
        cv.notify_one();
    }
};

BufferPool::BufferPool(IBufferAllocator* alloc, uint32_t w, uint32_t h, PixelFormat fmt,
                       int count, std::string name)
    : core_(std::make_shared<Core>()), w_(w), h_(h), fmt_(fmt), count_(count), name_(std::move(name)) {
    core_->alloc = alloc;
}

BufferPool::~BufferPool() {
    close();
}

bool BufferPool::init(std::string* err) {
    if (!core_->alloc) {
        if (err) *err = "BufferPool: null allocator";
        return false;
    }
    for (int i = 0; i < count_; ++i) {
        std::string e;
        DmaBuffer* b = core_->alloc->create(w_, h_, fmt_, i, &e);
        if (!b) {
            if (err) *err = "alloc " + name_ + "[" + std::to_string(i) + "]: " + e;
            return false;
        }
        b->name = name_;
        core_->owned.push_back(b);
        core_->free_list.push_back(b);
    }
    return true;
}

BufferPtr BufferPool::acquire(int timeout_ms) {
    std::unique_lock<std::mutex> lk(core_->m);
    auto pred = [this] { return !core_->free_list.empty() || core_->closed; };
    if (timeout_ms < 0) {
        core_->cv.wait(lk, pred);
    } else {
        core_->cv.wait_for(lk, std::chrono::milliseconds(timeout_ms), pred);
    }
    if (core_->free_list.empty()) return nullptr;

    DmaBuffer* b = core_->free_list.back();
    core_->free_list.pop_back();
    std::shared_ptr<Core> core = core_;
    // 最后一个引用释放时把 buffer 归还 free_list；只要还有外部引用，Core 就不会析构
    return BufferPtr(b, [core](DmaBuffer* p) { core->give_back(p); });
}

void BufferPool::close() {
    {
        std::lock_guard<std::mutex> lk(core_->m);
        core_->closed = true;
    }
    core_->cv.notify_all();
}

int BufferPool::free_count() const {
    std::lock_guard<std::mutex> lk(core_->m);
    return static_cast<int>(core_->free_list.size());
}

}  // namespace edgecam
