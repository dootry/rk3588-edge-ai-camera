// SPDX-License-Identifier: MIT
// RKMPP 硬件解码器：H.265 / H.264 码流 -> NV12 dma-buf（MPP_BUFFER_TYPE_DRM）
//
// 关键点：
//  - 输出缓冲组使用 MPP_BUFFER_TYPE_DRM，mpp_buffer_get_fd() 可直接得到 dma-buf fd，
//    交给 RGA / RKNN / DRM 零拷贝使用，CPU 全程不触碰像素。
//  - mpp_frame_deinit 会归还帧到解码器内部缓冲池，因此必须让 MppFrame 的生命周期
//    覆盖到下游 RGA 使用完毕：这里把 mpp_frame_deinit 绑定到 DmaBuffer 的自定义 deleter。
//  - 码流 packet 由调用方在 decode_put_packet 成功后立即释放；MPP 会拷贝进内部 packet 缓冲。
#include <chrono>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <thread>

#include "hw_internal.h"

extern "C" {
#include <rockchip/mpp_buffer.h>
#include <rockchip/mpp_err.h>
#include <rockchip/mpp_frame.h>
#include <rockchip/mpp_packet.h>
#include <rockchip/rk_mpi.h>
}

namespace edgecam {
namespace hw {
namespace {

using Clock = std::chrono::steady_clock;

class MppDecoder : public IVideoDecoder {
public:
    ~MppDecoder() override { close(); }

    bool init(const Config& cfg, std::string* err) override {
        const MppCodingType coding = (cfg.codec == Codec::H264) ? MPP_VIDEO_CodingAVC : MPP_VIDEO_CodingHEVC;
        MPP_RET ret = mpp_create(&ctx_, &mpi_);
        if (ret != MPP_OK) {
            if (err) *err = "mpp_create 失败, ret=" + std::to_string(static_cast<int>(ret));
            return false;
        }
        ret = mpp_init(ctx_, MPP_CTX_DEC, coding);
        if (ret != MPP_OK) {
            if (err) *err = "mpp_init 失败, ret=" + std::to_string(static_cast<int>(ret));
            return false;
        }
        // 外部缓冲组：DRM 类型缓冲池，解码输出可直接导出 dma-buf fd
        ret = mpp_buffer_group_get_internal(&frm_grp_, MPP_BUFFER_TYPE_DRM);
        if (ret != MPP_OK) {
            if (err) *err = "mpp_buffer_group_get_internal 失败, ret=" + std::to_string(static_cast<int>(ret));
            return false;
        }
        ret = mpi_->control(ctx_, MPP_DEC_SET_EXT_BUF_GROUP, frm_grp_);
        if (ret != MPP_OK) {
            if (err) *err = "MPP_DEC_SET_EXT_BUF_GROUP 失败, ret=" + std::to_string(static_cast<int>(ret));
            return false;
        }
        std::printf("[mpp] 解码器初始化完成 (%s)，输出缓冲类型 DRM/dma-buf\n",
                    cfg.codec == Codec::H264 ? "H.264" : "H.265");
        return true;
    }

    BufferPtr decode(const PacketView& pkt, uint64_t* pts_us, std::string* err) override {
        if (!ctx_ || !mpi_) {
            if (err) *err = "MPP 未初始化";
            return nullptr;
        }
        if (!pkt.data || pkt.size == 0) {
            if (err) *err = "空码流包";
            return nullptr;
        }

        MppPacket packet = nullptr;
        if (mpp_packet_init(&packet, const_cast<uint8_t*>(pkt.data), pkt.size) != MPP_OK) {
            if (err) *err = "mpp_packet_init 失败";
            return nullptr;
        }
        mpp_packet_set_pts(packet, static_cast<RK_S64>(pkt.pts_us));

        // 1) 送入码流。若包队列已满，先取帧腾出空间再重试
        MPP_RET ret = mpi_->decode_put_packet(ctx_, packet);
        const auto put_deadline = Clock::now() + std::chrono::milliseconds(100);
        while (ret != MPP_OK && Clock::now() < put_deadline) {
            MppFrame f = nullptr;
            if (mpi_->decode_get_frame(ctx_, &f) == MPP_OK && f) {
                ready_.push_back(f);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            ret = mpi_->decode_put_packet(ctx_, packet);
        }
        mpp_packet_deinit(&packet);
        if (ret != MPP_OK) {
            if (err) *err = "decode_put_packet 失败, ret=" + std::to_string(static_cast<int>(ret));
            return nullptr;
        }

        // 2) 取一帧 NV12
        const auto get_deadline = Clock::now() + std::chrono::milliseconds(300);
        while (Clock::now() < get_deadline) {
            MppFrame frame = nullptr;
            if (!ready_.empty()) {
                frame = ready_.front();
                ready_.pop_front();
            } else {
                ret = mpi_->decode_get_frame(ctx_, &frame);
                if (ret != MPP_OK || !frame) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
            }
            if (!frame) continue;

            if (mpp_frame_get_info_change(frame)) {
                // 首帧/分辨率变化：MPP 要求重新下发外部缓冲组
                mpi_->control(ctx_, MPP_DEC_SET_EXT_BUF_GROUP, frm_grp_);
                mpp_frame_deinit(&frame);
                continue;
            }
            if (mpp_frame_get_errinfo(frame) || mpp_frame_get_discard(frame)) {
                mpp_frame_deinit(&frame);
                continue;
            }
            MppBuffer buf = mpp_frame_get_buffer(frame);
            if (!buf) {
                mpp_frame_deinit(&frame);
                continue;
            }

            auto* db = new DmaBuffer();
            db->fd = mpp_buffer_get_fd(buf);
            db->vaddr = nullptr;  // 零拷贝：CPU 不解码、不访问像素
            db->size = mpp_buffer_get_size(buf);
            db->width = mpp_frame_get_width(frame);
            db->height = mpp_frame_get_height(frame);
            db->stride = mpp_frame_get_hor_stride(frame);
            db->vstride = mpp_frame_get_ver_stride(frame);
            db->format = PixelFormat::NV12;
            db->name = "mpp-nv12";

            const int64_t fpts = static_cast<int64_t>(mpp_frame_get_pts(frame));
            if (fpts >= 0) *pts_us = static_cast<uint64_t>(fpts);

            return BufferPtr(db, [frame](DmaBuffer* p) mutable {
                MppFrame f = frame;
                mpp_frame_deinit(&f);
                delete p;
            });
        }
        if (err) *err = "decode_get_frame 超时（码流可能不完整或缺少 SPS/PPS）";
        return nullptr;
    }

    void close() override {
        while (!ready_.empty()) {
            MppFrame f = ready_.front();
            ready_.pop_front();
            mpp_frame_deinit(&f);
        }
        if (mpi_ && ctx_) {
            mpi_->reset(ctx_);
        }
        if (frm_grp_) {
            mpp_buffer_group_put(frm_grp_);
            frm_grp_ = nullptr;
        }
        if (ctx_) {
            mpp_destroy(ctx_);
            ctx_ = nullptr;
            mpi_ = nullptr;
        }
    }

private:
    MppCtx ctx_ = nullptr;
    MppApi* mpi_ = nullptr;
    MppBufferGroup frm_grp_ = nullptr;
    std::deque<MppFrame> ready_;
};

}  // namespace

std::unique_ptr<IVideoDecoder> make_mpp_decoder() {
    return std::make_unique<MppDecoder>();
}

}  // namespace hw
}  // namespace edgecam
