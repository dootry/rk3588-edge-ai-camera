// SPDX-License-Identifier: MIT
// 触摸输入：读取 /dev/input/eventX 的 MT protocol B 事件，并用 /etc/pointercal
// （tslib 标定输出，格式：a b c d e f s）把原始触摸坐标变换为显示像素坐标：
//   x' = (a*x + b*y + c) / s
//   y' = (d*x + e*y + f) / s
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <linux/input.h>
#include <string>
#include <unistd.h>
#include <vector>

#include "hw_internal.h"

namespace edgecam {
namespace hw {
namespace {

class TouchInput : public ITouch {
public:
    bool open(const Config& cfg, std::string* err) override {
        w_ = cfg.disp_w;
        h_ = cfg.disp_h;
        load_pointercal(cfg.pointercal_path);
        fd_ = ::open(cfg.touch_dev.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) {
            if (err) *err = "打开 " + cfg.touch_dev + " 失败: " + std::strerror(errno);
            return false;
        }
        std::printf("[touch] %s 已打开（%s），屏幕 %dx%d\n", cfg.touch_dev.c_str(),
                    has_calib_ ? "已加载 pointercal" : "未找到 pointercal，暂用原始坐标", w_, h_);
        return true;
    }

    void poll(std::vector<TouchPoint>* out) override {
        if (fd_ >= 0) {
            input_event ev{};
            bool changed = false;
            while (::read(fd_, &ev, sizeof(ev)) == static_cast<ssize_t>(sizeof(ev))) {
                if (ev.type == EV_ABS) {
                    switch (ev.code) {
                        case ABS_MT_SLOT:
                            if (ev.value >= 0 && ev.value < kMaxSlots) cur_slot_ = ev.value;
                            break;
                        case ABS_MT_TRACKING_ID:
                            slots_[cur_slot_].id = ev.value;
                            changed = true;
                            break;
                        case ABS_MT_POSITION_X:
                            slots_[cur_slot_].raw_x = ev.value;
                            break;
                        case ABS_MT_POSITION_Y:
                            slots_[cur_slot_].raw_y = ev.value;
                            break;
                        default:
                            break;
                    }
                } else if (ev.type == EV_SYN && ev.code == SYN_REPORT) {
                    changed = true;
                }
            }
            if (changed) rebuild_active();
        }
        *out = active_;
    }

    void close() override {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

private:
    static constexpr int kMaxSlots = 10;
    struct Slot {
        int id = -1;
        int raw_x = 0;
        int raw_y = 0;
    };

    void load_pointercal(const std::string& path) {
        std::ifstream f(path);
        long long v[7] = {0, 0, 0, 0, 0, 0, 1};
        if (f >> v[0] >> v[1] >> v[2] >> v[3] >> v[4] >> v[5] >> v[6] && v[6] != 0) {
            a_ = v[0];
            b_ = v[1];
            c_ = v[2];
            d_ = v[3];
            e_ = v[4];
            f_ = v[5];
            s_ = v[6];
            has_calib_ = true;
        } else {
            has_calib_ = false;
            std::fprintf(stderr, "[touch] 未读取到有效的 %s，使用原始坐标（可先运行 ts_calibrate）\n", path.c_str());
        }
    }

    void map_point(int rx, int ry, int* dx, int* dy) const {
        int x = rx, y = ry;
        if (has_calib_ && s_ != 0) {
            x = static_cast<int>((a_ * rx + b_ * ry + c_) / s_);
            y = static_cast<int>((d_ * rx + e_ * ry + f_) / s_);
        }
        *dx = std::min(std::max(x, 0), w_ - 1);
        *dy = std::min(std::max(y, 0), h_ - 1);
    }

    void rebuild_active() {
        active_.clear();
        for (int i = 0; i < kMaxSlots; ++i) {
            if (slots_[i].id < 0) continue;
            TouchPoint p;
            p.down = true;
            map_point(slots_[i].raw_x, slots_[i].raw_y, &p.x, &p.y);
            active_.push_back(p);
        }
    }

    int fd_ = -1;
    int w_ = 0, h_ = 0;
    int cur_slot_ = 0;
    Slot slots_[kMaxSlots];
    std::vector<TouchPoint> active_;

    bool has_calib_ = false;
    long long a_ = 0, b_ = 0, c_ = 0, d_ = 0, e_ = 0, f_ = 0, s_ = 1;
};

constexpr int TouchInput::kMaxSlots;

}  // namespace

std::unique_ptr<ITouch> make_touch_input() {
    return std::make_unique<TouchInput>();
}

}  // namespace hw
}  // namespace edgecam
