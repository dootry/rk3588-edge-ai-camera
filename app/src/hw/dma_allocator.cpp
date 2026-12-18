// SPDX-License-Identifier: MIT
// dma-buf 分配器：通过 /dev/dma_heap/* 分配物理连续/可被硬件共享的缓冲，并 mmap 供 CPU 访问。
// 零拷贝链路中 RGA / RKNN / DRM 都直接引用这里分配的 dma-buf fd。
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <linux/dma-heap.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "hw_internal.h"

namespace edgecam {
namespace hw {
namespace {

class DmaHeapAllocator : public IBufferAllocator {
public:
    ~DmaHeapAllocator() override {
        if (heap_fd_ >= 0) ::close(heap_fd_);
    }

    DmaBuffer* create(uint32_t w, uint32_t h, PixelFormat fmt, int index, std::string* err) override {
        if (!ensure_open(err)) return nullptr;
        const size_t bytes = image_size(w, h, fmt);
        const size_t alloc_size = (bytes + 4095u) & ~static_cast<size_t>(4095u);
        if (alloc_size == 0) {
            if (err) *err = "非法缓冲尺寸";
            return nullptr;
        }
        dma_heap_allocation_data data{};
        data.len = alloc_size;
        data.fd_flags = O_RDWR | O_CLOEXEC;
        data.heap_flags = 0;
        if (ioctl(heap_fd_, DMA_HEAP_IOCTL_ALLOC, &data) < 0) {
            if (err) *err = std::string("DMA_HEAP_IOCTL_ALLOC: ") + std::strerror(errno);
            return nullptr;
        }
        const int fd = static_cast<int>(data.fd);
        void* va = mmap(nullptr, alloc_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (va == MAP_FAILED) {
            const int e = errno;
            ::close(fd);
            if (err) *err = std::string("mmap(dma-buf): ") + std::strerror(e);
            return nullptr;
        }
        auto* b = new DmaBuffer();
        b->fd = fd;
        b->vaddr = va;
        b->size = alloc_size;
        b->width = w;
        b->height = h;
        b->stride = format_stride(w, fmt);
        b->vstride = h;
        b->format = fmt;
        b->index = index;
        b->name = "dma-heap";
        return b;
    }

    void destroy(DmaBuffer* b) override {
        if (!b) return;
        if (b->vaddr && b->vaddr != MAP_FAILED) {
            munmap(b->vaddr, b->size);
        }
        if (b->fd >= 0) ::close(b->fd);
        delete b;
    }

private:
    bool ensure_open(std::string* err) {
        if (heap_fd_ >= 0) return true;
        // 优先 uncached：避免 CPU 写显示缓冲后出现 cache 一致性/花屏问题
        static const char* kCandidates[] = {
            "/dev/dma_heap/system-uncached-dma32",
            "/dev/dma_heap/system-uncached",
            "/dev/dma_heap/system",
            "/dev/dma_heap/linux,cma",
        };
        for (const char* p : kCandidates) {
            heap_fd_ = ::open(p, O_RDWR | O_CLOEXEC);
            if (heap_fd_ >= 0) {
                std::fprintf(stderr, "[dma-heap] 使用 %s\n", p);
                return true;
            }
        }
        if (err) {
            *err = "无法打开 /dev/dma_heap/*（需内核启用 CONFIG_DMABUF_HEAPS，且运行用户对节点有读写权限）";
        }
        return false;
    }

    int heap_fd_ = -1;
};

}  // namespace

std::unique_ptr<IBufferAllocator> make_dma_heap_allocator() {
    return std::make_unique<DmaHeapAllocator>();
}

}  // namespace hw
}  // namespace edgecam
