// SPDX-License-Identifier: MIT
// 后处理单元测试：letterbox 计算、raw logits 解码、letterbox 反变换、按类 NMS
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "edgecam/config.h"
#include "edgecam/postprocess.h"
#include "edgecam/sim_util.h"

using namespace edgecam;

static int g_fail = 0;

#define CHECK(cond, msg)                                                           \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::printf("  [FAIL] %s (%s:%d)\n", msg, __FILE__, __LINE__);         \
            ++g_fail;                                                              \
        }                                                                          \
    } while (0)

static void check_near(float got, float want, float tol, const char* msg) {
    if (std::fabs(got - want) > tol) {
        std::printf("  [FAIL] %s: got %.2f want %.2f (±%.2f)\n", msg, got, want, tol);
        ++g_fail;
    }
}

static void test_letterbox() {
    std::printf("[test] letterbox 计算\n");
    LetterboxInfo a = compute_letterbox(1280, 720, 640, 640);
    check_near(a.scale, 0.5f, 1e-6f, "1280x720 scale");
    check_near((float)a.resized_w, 640.f, 0.01f, "1280x720 resized_w");
    check_near((float)a.resized_h, 360.f, 0.01f, "1280x720 resized_h");
    check_near((float)a.pad_x, 0.f, 0.01f, "1280x720 pad_x");
    check_near((float)a.pad_y, 140.f, 0.01f, "1280x720 pad_y");

    LetterboxInfo b = compute_letterbox(1280, 960, 640, 640);
    check_near(b.scale, 0.5f, 1e-6f, "4:3 scale");
    check_near((float)b.resized_w, 640.f, 0.01f, "4:3 resized_w");
    check_near((float)b.resized_h, 480.f, 0.01f, "4:3 resized_h");
    check_near((float)b.pad_x, 0.f, 0.01f, "4:3 pad_x");
    check_near((float)b.pad_y, 80.f, 0.01f, "4:3 pad_y");

    LetterboxInfo c = compute_letterbox(1920, 1080, 640, 640);
    check_near(c.scale, 1.f / 3.f, 1e-5f, "1080p scale");
    check_near((float)c.resized_h, 360.f, 0.01f, "1080p resized_h");
    check_near((float)c.pad_y, 140.f, 0.01f, "1080p pad_y");
}

static void test_single_box() {
    std::printf("[test] 单目标：logits 解码 + reverse-letterbox\n");
    Config cfg;
    cfg.model_w = 640;
    cfg.model_h = 640;
    cfg.cls_num = 80;
    cfg.conf_thres = 0.25f;
    cfg.iou_thres = 0.45f;

    std::vector<Tensor> outs;
    init_yolov5_outputs(&outs, 640, 640, cfg.cls_num);
    // P4/16 尺度（40x40），anchor 1：在 letterbox 坐标中心 (320,320)，宽 120 高 80
    encode_yolov5_box(&outs, 1, 320.f, 320.f, 120.f, 80.f, 0, 0.90f, 1);

    // 源 1280x720：scale=0.5, pad_y=140 → 源中心 ((320-0)/0.5, (320-140)/0.5) = (640, 360)
    LetterboxInfo lb = compute_letterbox(1280, 720, 640, 640);
    auto dets = postprocess_yolov5(outs, cfg, lb);
    CHECK(dets.size() == 1, "应解出 1 个目标");
    if (dets.size() == 1) {
        const Detection& d = dets[0];
        CHECK(d.cls == 0, "类别应为 0");
        check_near(d.conf, 0.90f * 0.95f / 0.95f, 0.02f, "conf ≈ 0.90");
        check_near(d.x1, 520.f, 2.5f, "x1");
        check_near(d.y1, 280.f, 2.5f, "y1");
        check_near(d.x2, 760.f, 2.5f, "x2");
        check_near(d.y2, 440.f, 2.5f, "y2");
    }

    // 源 1920x1080：scale=1/3, pad_y=140 → 源中心 (960, 540)，尺寸 (360, 240)
    LetterboxInfo lb2 = compute_letterbox(1920, 1080, 640, 640);
    auto dets2 = postprocess_yolov5(outs, cfg, lb2);
    CHECK(dets2.size() == 1, "1080p 应解出 1 个目标");
    if (dets2.size() == 1) {
        const Detection& d = dets2[0];
        check_near((d.x1 + d.x2) * 0.5f, 960.f, 3.0f, "1080p 中心 x");
        check_near((d.y1 + d.y2) * 0.5f, 540.f, 3.0f, "1080p 中心 y");
        check_near(d.x2 - d.x1, 360.f, 3.0f, "1080p 宽");
        check_near(d.y2 - d.y1, 240.f, 3.0f, "1080p 高");
    }

    // 阈值过滤：conf_thres 高于 0.90 后应无输出
    cfg.conf_thres = 0.95f;
    auto none = postprocess_yolov5(outs, cfg, lb);
    CHECK(none.empty(), "conf 阈值过滤");
}

static void test_nms_and_multiclass() {
    std::printf("[test] 按类 NMS 与多尺度多类别\n");
    Config cfg;
    cfg.cls_num = 80;
    cfg.conf_thres = 0.25f;
    cfg.iou_thres = 0.45f;

    std::vector<Tensor> outs;
    init_yolov5_outputs(&outs, 640, 640, cfg.cls_num);
    // 同一位置附近两个高度重叠的 person（P4/16 的 anchor1 与 anchor0）
    encode_yolov5_box(&outs, 1, 300.f, 300.f, 100.f, 80.f, 0, 0.90f, 1);
    encode_yolov5_box(&outs, 1, 305.f, 303.f, 100.f, 80.f, 0, 0.70f, 0);
    // 一个不重叠的 car（P3/8，anchor2）
    encode_yolov5_box(&outs, 0, 500.f, 500.f, 60.f, 50.f, 2, 0.85f, 2);

    LetterboxInfo lb = compute_letterbox(640, 480, 640, 640);
    auto dets = postprocess_yolov5(outs, cfg, lb);
    CHECK(dets.size() == 2, "重叠同类应被 NMS 合并，共 2 个目标");
    if (dets.size() == 2) {
        CHECK(dets[0].cls == 0 && dets[1].cls == 2, "类别应为 {0, 2}");
        CHECK(dets[0].conf > 0.85f && dets[1].conf > 0.80f, "按 conf 降序且保留高分框");
        CHECK(dets[0].conf > 0.88f, "应保留 conf=0.90 的框而不是 0.70 的框");
    }

    // 换算到源（640x480）：lb.scale=1, pad_y=80
    if (dets.size() == 2) {
        check_near((dets[1].y1 + dets[1].y2) * 0.5f, 420.f, 2.5f, "car 中心 y 反变换");
        check_near((dets[1].x1 + dets[1].x2) * 0.5f, 500.f, 2.5f, "car 中心 x 反变换");
    }

    // 空输出 / 异常 shape 不崩溃
    std::vector<Tensor> bad(1);
    bad[0].dims = {1, 10, 10, 10};
    bad[0].data.assign(1000, 0.0f);
    auto none = postprocess_yolov5(bad, cfg, lb);
    CHECK(none.empty(), "非法通道数应被忽略");
}

int main() {
    test_letterbox();
    test_single_box();
    test_nms_and_multiclass();
    if (g_fail == 0) {
        std::printf("ALL TESTS PASSED\n");
        return 0;
    }
    std::printf("%d CHECK(S) FAILED\n", g_fail);
    return 1;
}
