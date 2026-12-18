// SPDX-License-Identifier: MIT
// 命令行参数解析
#include "config.h"

#include <cstdlib>
#include <cstring>

namespace edgecam {

const char* Config::usage() {
    return
        "用法: edgecam [选项]\n"
        "  --mode <hw|sim>          运行模式（默认 hw）\n"
        "  --source <stream|camera> 采集源类型（默认 stream: H.265 码流经 MPP 解码）\n"
        "  --camera-dev <path>      V4L2 采集节点（默认 /dev/video0）\n"
        "  --display-dev <path>     DRM 设备节点（默认 /dev/dri/card0）\n"
        "  --model <path>           RKNN 模型路径（默认 /usr/share/edgecam/yolov5s_rk3588.rknn）\n"
        "  --labels <path>          类别标签文件（默认 /usr/share/edgecam/coco_80.txt）\n"
        "  --touch-dev <path>       触摸 input 节点（默认 /dev/input/event2）\n"
        "  --pointercal <path>      tslib 标定文件（默认 /etc/pointercal）\n"
        "  --dump-dir <dir>         sim: BMP 输出目录（默认 out）\n"
        "  --codec <hevc|h264>      码流类型（默认 hevc）\n"
        "  --v4l2-fmt <fourcc>      V4L2 像素格式（默认 HEVC）\n"
        "  --src-w <px> --src-h <px> 源分辨率（默认 1280x720；sim 为生成图像尺寸）\n"
        "  --disp-w <px> --disp-h <px> 显示分辨率（默认 800x480）\n"
        "  --rotation <0|90|180|270>   RGA 显示旋转（默认 0）\n"
        "  --npu-cores <1..3>       NPU 并行核数（默认 3）\n"
        "  --model-w <px> --model-h <px> 模型输入尺寸（默认 640x640）\n"
        "  --conf <0..1> --iou <0..1>    置信度 / NMS IoU 阈值（默认 0.25 / 0.45）\n"
        "  --frames <N>             处理 N 帧后退出（0=不限；sim 未指定时默认 30）\n"
        "  --fps <N>                sim 模拟帧率（默认 30）\n"
        "  --dump-every <N>         sim 每 N 帧保存一张 BMP（默认 10，0 关闭）\n"
        "  --no-npu --no-display --no-touch  关闭对应分支\n"
        "  --bench                  周期性打印性能统计\n"
        "  -h, --help               显示本帮助\n";
}

namespace {

bool need_value(int argc, char** argv, int* i, const char** val, std::string* err) {
    if (*i + 1 >= argc) {
        *err = std::string("选项缺少参数: ") + argv[*i];
        return false;
    }
    *val = argv[++(*i)];
    return true;
}

bool parse_int(const char* s, int* out, const char* name, std::string* err) {
    char* end = nullptr;
    long v = std::strtol(s, &end, 10);
    if (!s || !*s || (end && *end != '\0')) {
        *err = std::string("非法整数参数 ") + name + ": " + (s ? s : "");
        return false;
    }
    *out = static_cast<int>(v);
    return true;
}

bool parse_float(const char* s, float* out, const char* name, std::string* err) {
    char* end = nullptr;
    double v = std::strtod(s, &end);
    if (!s || !*s || (end && *end != '\0')) {
        *err = std::string("非法浮点参数 ") + name + ": " + (s ? s : "");
        return false;
    }
    *out = static_cast<float>(v);
    return true;
}

}  // namespace

bool Config::parse(int argc, char** argv, Config* out, std::string* err, bool* help) {
    Config cfg;
    *help = false;
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        const char* v = nullptr;
        if (!std::strcmp(a, "-h") || !std::strcmp(a, "--help")) {
            *help = true;
            return true;
        } else if (!std::strcmp(a, "--mode")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.mode = v;
        } else if (!std::strcmp(a, "--source")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.source = v;
        } else if (!std::strcmp(a, "--camera-dev")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.camera_dev = v;
        } else if (!std::strcmp(a, "--display-dev")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.display_dev = v;
        } else if (!std::strcmp(a, "--model")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.model_path = v;
        } else if (!std::strcmp(a, "--labels")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.labels_path = v;
        } else if (!std::strcmp(a, "--touch-dev")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.touch_dev = v;
        } else if (!std::strcmp(a, "--pointercal")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.pointercal_path = v;
        } else if (!std::strcmp(a, "--dump-dir")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.dump_dir = v;
        } else if (!std::strcmp(a, "--codec")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            std::string c = v;
            if (c == "hevc" || c == "HEVC") cfg.codec = Codec::HEVC;
            else if (c == "h264" || c == "H264") cfg.codec = Codec::H264;
            else { *err = "codec 仅支持 hevc / h264"; return false; }
        } else if (!std::strcmp(a, "--v4l2-fmt")) {
            if (!need_value(argc, argv, &i, &v, err)) return false;
            cfg.v4l2_fmt = v;
        } else if (!std::strcmp(a, "--src-w")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.src_w, a, err)) return false;
        } else if (!std::strcmp(a, "--src-h")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.src_h, a, err)) return false;
        } else if (!std::strcmp(a, "--disp-w")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.disp_w, a, err)) return false;
        } else if (!std::strcmp(a, "--disp-h")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.disp_h, a, err)) return false;
        } else if (!std::strcmp(a, "--rotation")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.rotation, a, err)) return false;
        } else if (!std::strcmp(a, "--npu-cores")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.npu_cores, a, err)) return false;
        } else if (!std::strcmp(a, "--model-w")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.model_w, a, err)) return false;
        } else if (!std::strcmp(a, "--model-h")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.model_h, a, err)) return false;
        } else if (!std::strcmp(a, "--conf")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_float(v, &cfg.conf_thres, a, err)) return false;
        } else if (!std::strcmp(a, "--iou")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_float(v, &cfg.iou_thres, a, err)) return false;
        } else if (!std::strcmp(a, "--frames")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.max_frames, a, err)) return false;
        } else if (!std::strcmp(a, "--fps")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.fps, a, err)) return false;
        } else if (!std::strcmp(a, "--dump-every")) {
            if (!need_value(argc, argv, &i, &v, err) || !parse_int(v, &cfg.dump_every, a, err)) return false;
        } else if (!std::strcmp(a, "--no-npu")) {
            cfg.enable_npu = false;
        } else if (!std::strcmp(a, "--no-display")) {
            cfg.enable_display = false;
        } else if (!std::strcmp(a, "--no-touch")) {
            cfg.enable_touch = false;
        } else if (!std::strcmp(a, "--bench")) {
            cfg.bench = true;
        } else {
            *err = std::string("未知选项: ") + a;
            return false;
        }
    }

    // 基本校验
    if (cfg.mode != "hw" && cfg.mode != "sim") {
        *err = "mode 仅支持 hw / sim";
        return false;
    }
    if (cfg.source != "stream" && cfg.source != "camera") {
        *err = "source 仅支持 stream / camera";
        return false;
    }
    if (cfg.rotation != 0 && cfg.rotation != 90 && cfg.rotation != 180 && cfg.rotation != 270) {
        *err = "rotation 仅支持 0/90/180/270";
        return false;
    }
    if (cfg.npu_cores < 1 || cfg.npu_cores > 3) {
        *err = "npu-cores 仅支持 1..3（RK3588 有 3 个 NPU 核）";
        return false;
    }
    if (cfg.src_w <= 0 || cfg.src_h <= 0 || cfg.disp_w <= 0 || cfg.disp_h <= 0 ||
        cfg.model_w <= 0 || cfg.model_h <= 0) {
        *err = "分辨率参数必须为正数";
        return false;
    }
    if (cfg.conf_thres <= 0 || cfg.conf_thres >= 1 || cfg.iou_thres <= 0 || cfg.iou_thres >= 1) {
        *err = "conf / iou 阈值请在 (0, 1) 内";
        return false;
    }
    if (cfg.max_frames < 0 || cfg.fps <= 0) {
        *err = "frames 不能为负，fps 必须为正";
        return false;
    }
    if (cfg.mode == "sim") {
        if (cfg.max_frames == 0) cfg.max_frames = 30;
        if (cfg.dump_dir.empty()) cfg.dump_dir = "out";
    }
    *out = cfg;
    return true;
}

}  // namespace edgecam
