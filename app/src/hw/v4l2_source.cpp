// SPDX-License-Identifier: MIT
// V4L2 采集源：从 /dev/videoX 以单平面 MMAP 流方式读取 CSI 侧输入的压缩码流（H.265/H.264）。
// 每个 dqbuf 得到的 buffer 通过 PacketView 零拷贝地交给 MPP 解码器，MPP 拷贝码流到内部
// packet 缓冲后立即 requeue，不占用采集缓冲。
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

#include "hw_internal.h"

namespace edgecam {
namespace hw {
namespace {

int xioctl(int fd, unsigned long req, void* arg) {
    int r;
    do {
        r = ioctl(fd, req, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

uint32_t fourcc_from_string(const std::string& s, uint32_t def) {
    if (s.size() == 4) {
        return v4l2_fourcc(s[0], s[1], s[2], s[3]);
    }
    return def;
}

class V4l2Source : public IPacketSource {
public:
    bool open(const Config& cfg, std::string* err) override {
        fd_ = ::open(cfg.camera_dev.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) {
            set_err(err, "open " + cfg.camera_dev);
            return false;
        }
        v4l2_capability cap{};
        if (xioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
            set_err(err, "VIDIOC_QUERYCAP");
            return false;
        }
        const uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
        if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING)) {
            if (err) *err = "设备不支持 V4L2 单平面流采集 (V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING)";
            return false;
        }

        v4l2_format fmt{};
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = static_cast<uint32_t>(cfg.src_w);
        fmt.fmt.pix.height = static_cast<uint32_t>(cfg.src_h);
        fmt.fmt.pix.pixelformat = fourcc_from_string(cfg.v4l2_fmt, V4L2_PIX_FMT_HEVC);
        fmt.fmt.pix.field = V4L2_FIELD_ANY;
        if (xioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
            set_err(err, "VIDIOC_S_FMT");
            return false;
        }
        std::printf("[v4l2] %s: fmt %ux%u fourcc=%c%c%c%c sizeimage=%u\n", cfg.camera_dev.c_str(),
                    fmt.fmt.pix.width, fmt.fmt.pix.height, fmt.fmt.pix.pixelformat & 0xFF,
                    (fmt.fmt.pix.pixelformat >> 8) & 0xFF, (fmt.fmt.pix.pixelformat >> 16) & 0xFF,
                    (fmt.fmt.pix.pixelformat >> 24) & 0xFF, fmt.fmt.pix.sizeimage);
        if (fmt.fmt.pix.pixelformat != fourcc_from_string(cfg.v4l2_fmt, V4L2_PIX_FMT_HEVC)) {
            if (err) *err = "驱动未接受请求的像素格式（请核对该 V4L2 节点输出的 fourcc）";
            return false;
        }

        v4l2_requestbuffers req{};
        req.count = 4;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd_, VIDIOC_REQBUFS, &req) < 0) {
            set_err(err, "VIDIOC_REQBUFS");
            return false;
        }
        if (req.count < 2) {
            if (err) *err = "V4L2 可用缓冲数量不足（<2）";
            return false;
        }
        bufs_.resize(req.count);
        for (uint32_t i = 0; i < req.count; ++i) {
            v4l2_buffer buf{};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            if (xioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) {
                set_err(err, "VIDIOC_QUERYBUF");
                return false;
            }
            void* p = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buf.m.offset);
            if (p == MAP_FAILED) {
                set_err(err, "mmap");
                return false;
            }
            bufs_[i].start = p;
            bufs_[i].length = buf.length;
            if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
                set_err(err, "VIDIOC_QBUF");
                return false;
            }
        }
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
            set_err(err, "VIDIOC_STREAMON");
            return false;
        }
        streaming_ = true;
        seq_ = 0;
        return true;
    }

    bool dequeue(PacketView* pkt, int timeout_ms) override {
        if (fd_ < 0) return false;
        pollfd pfd{fd_, POLLIN, 0};
        const int pr = ::poll(&pfd, 1, timeout_ms);
        if (pr <= 0) return false;
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            std::fprintf(stderr, "[v4l2] poll error events=0x%x\n", pfd.revents);
            return false;
        }
        v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd_, VIDIOC_DQBUF, &buf) < 0) {
            if (errno != EAGAIN) set_err(nullptr, "VIDIOC_DQBUF");
            return false;
        }
        if (buf.index >= bufs_.size()) return false;
        pkt->data = static_cast<const uint8_t*>(bufs_[buf.index].start);
        pkt->size = buf.bytesused;
        pkt->pts_us =
            static_cast<uint64_t>(buf.timestamp.tv_sec) * 1000000ull + static_cast<uint64_t>(buf.timestamp.tv_usec);
        pkt->seq = seq_++;
        pkt->owner = reinterpret_cast<void*>(static_cast<uintptr_t>(buf.index));
        return true;
    }

    void requeue(void* owner) override {
        if (fd_ < 0 || !owner) return;
        const uint32_t idx = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(owner));
        if (idx >= bufs_.size()) return;
        v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = idx;
        if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
            std::fprintf(stderr, "[v4l2] VIDIOC_QBUF(%u) 失败: %s\n", idx, std::strerror(errno));
        }
    }

    bool eof() const override { return false; }

    void close() override {
        if (fd_ < 0) return;
        if (streaming_) {
            int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            xioctl(fd_, VIDIOC_STREAMOFF, &type);
            streaming_ = false;
        }
        for (auto& b : bufs_) {
            if (b.start && b.start != MAP_FAILED) munmap(b.start, b.length);
        }
        bufs_.clear();
        v4l2_requestbuffers req{};
        req.count = 0;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        xioctl(fd_, VIDIOC_REQBUFS, &req);
        ::close(fd_);
        fd_ = -1;
    }

private:
    struct MmapBuf {
        void* start = nullptr;
        size_t length = 0;
    };

    static void set_err(std::string* err, const std::string& what) {
        if (err) *err = "V4L2 " + what + ": " + std::strerror(errno);
    }

    int fd_ = -1;
    bool streaming_ = false;
    std::vector<MmapBuf> bufs_;
    uint32_t seq_ = 0;
};

}  // namespace

std::unique_ptr<IPacketSource> make_v4l2_source() {
    return std::make_unique<V4l2Source>();
}

}  // namespace hw
}  // namespace edgecam
