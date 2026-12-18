// SPDX-License-Identifier: MIT
// 运行参数（命令行解析见 src/config.cpp）
#pragma once

#include <string>

#include "types.h"

namespace edgecam {

struct Config {
    std::string mode = "hw";          // hw | sim
    std::string source = "stream";    // stream(MPP 解码) | camera(V4L2 直接 NV12)
    std::string camera_dev = "/dev/video0";
    std::string display_dev = "/dev/dri/card0";
    std::string model_path = "/usr/share/edgecam/yolov5s_rk3588.rknn";
    std::string labels_path = "/usr/share/edgecam/coco_80.txt";
    std::string touch_dev = "/dev/input/event2";
    std::string pointercal_path = "/etc/pointercal";
    std::string dump_dir;             // sim: BMP 输出目录，空则默认 out

    Codec codec = Codec::HEVC;
    std::string v4l2_fmt = "HEVC";    // V4L2 fourcc，如 HEVC / H264

    int src_w = 1280, src_h = 720;    // 源分辨率提示（sim 源图尺寸；hw 仅作为 S_FMT 初值）
    int disp_w = 800, disp_h = 480;   // 显示分辨率（hw 下尽量匹配 DRM mode）
    int rotation = 0;                 // 显示旋转：0/90/180/270（顺时针）
    int npu_cores = 3;                // 使用的 NPU 核数（RK3588: 1..3）
    int model_w = 640, model_h = 640;
    int cls_num = 80;
    float conf_thres = 0.25f;
    float iou_thres = 0.45f;
    int max_frames = 0;               // 0 = 不限（hw 默认）；sim 未指定时默认 30
    int fps = 30;                     // sim 帧率
    int dump_every = 10;              // sim: 每 N 帧保存一张 BMP（0 关闭）
    bool enable_npu = true;
    bool enable_display = true;
    bool enable_touch = true;
    bool bench = false;               // 周期性打印性能统计

    // 返回 false 表示参数错误；help=true 表示打印 usage 后退出
    static bool parse(int argc, char** argv, Config* out, std::string* err, bool* help);
    static const char* usage();
};

}  // namespace edgecam
