// SPDX-License-Identifier: MIT
#include "postprocess.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace edgecam {
namespace {

inline float sigmoid(float x) {
    return 1.0f / (1.0f + std::exp(-x));
}

struct Cand {
    float x1, y1, x2, y2;
    float conf;
    int cls;
};

inline float iou(const Cand& a, const Cand& b) {
    float ix1 = std::max(a.x1, b.x1);
    float iy1 = std::max(a.y1, b.y1);
    float ix2 = std::min(a.x2, b.x2);
    float iy2 = std::min(a.y2, b.y2);
    float iw = ix2 - ix1;
    float ih = iy2 - iy1;
    if (iw <= 0 || ih <= 0) return 0.0f;
    float inter = iw * ih;
    float ua = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter;
    return ua > 0 ? inter / ua : 0.0f;
}

}  // namespace

LetterboxInfo compute_letterbox(int src_w, int src_h, int input_w, int input_h) {
    LetterboxInfo lb;
    lb.src_w = src_w;
    lb.src_h = src_h;
    lb.input_w = input_w;
    lb.input_h = input_h;
    float scale = std::min(static_cast<float>(input_w) / src_w, static_cast<float>(input_h) / src_h);
    lb.scale = scale;
    lb.resized_w = static_cast<int>(std::lround(src_w * scale));
    lb.resized_h = static_cast<int>(std::lround(src_h * scale));
    if (lb.resized_w > input_w) lb.resized_w = input_w;
    if (lb.resized_h > input_h) lb.resized_h = input_h;
    lb.pad_x = (input_w - lb.resized_w) / 2;
    lb.pad_y = (input_h - lb.resized_h) / 2;
    return lb;
}

std::vector<Detection> postprocess_yolov5(const std::vector<Tensor>& outputs,
                                          const Config& cfg,
                                          const LetterboxInfo& lb) {
    std::vector<Detection> dets;
    if (cfg.cls_num <= 0 || outputs.empty() || lb.scale <= 0.0f) return dets;

    const int nc = cfg.cls_num;
    const int no = 5 + nc;  // 每个 anchor 的属性数
    const float conf_th = cfg.conf_thres;
    std::vector<Cand> cands;

    for (const Tensor& t : outputs) {
        if (t.dims.size() != 4 || t.dims[0] != 1) continue;
        const int C = t.dims[1];
        const int H = t.dims[2];
        const int W = t.dims[3];
        if (H <= 0 || W <= 0 || C != 3 * no) continue;
        // 由特征图宽高反推 stride，并匹配到 P3/P4/P5 的 anchor 组
        const int stride = cfg.model_w / W;
        if (stride <= 0 || cfg.model_h / H != stride) continue;
        int si = -1;
        for (int k = 0; k < 3; ++k) {
            if (kYoloStrides[k] == stride) {
                si = k;
                break;
            }
        }
        if (si < 0) continue;
        if (t.data.size() < static_cast<size_t>(C) * H * W) continue;

        const float* p = t.data.data();
        const size_t plane = static_cast<size_t>(H) * W;

        for (int a = 0; a < 3; ++a) {
            const float* pa = p + static_cast<size_t>(a) * no * plane;
            for (int y = 0; y < H; ++y) {
                for (int x = 0; x < W; ++x) {
                    const size_t cell = static_cast<size_t>(y) * W + x;
                    // 1) 先看 objectness（raw logit -> sigmoid）
                    const float obj = sigmoid(pa[4 * plane + cell]);
                    if (obj < conf_th) continue;

                    // 2) 只在通过 obj 阈值时扫描类别（取最大 raw logit 再 sigmoid）
                    int best_cls = -1;
                    float best_raw = -std::numeric_limits<float>::max();
                    for (int k = 0; k < nc; ++k) {
                        const float v = pa[(5 + k) * plane + cell];
                        if (v > best_raw) {
                            best_raw = v;
                            best_cls = k;
                        }
                    }
                    if (best_cls < 0) continue;
                    const float conf = obj * sigmoid(best_raw);
                    if (conf < conf_th) continue;

                    // 3) 解码框：cx = (sigmoid(tx)*2 - 0.5 + gx) * stride
                    //            bw = (sigmoid(tw)*2)^2 * anchor_w
                    const float tx = sigmoid(pa[0 * plane + cell]);
                    const float ty = sigmoid(pa[1 * plane + cell]);
                    const float tw = sigmoid(pa[2 * plane + cell]);
                    const float th = sigmoid(pa[3 * plane + cell]);
                    const float cx = (tx * 2.0f - 0.5f + x) * stride;
                    const float cy = (ty * 2.0f - 0.5f + y) * stride;
                    const float aw = kYoloAnchors[si][a][0];
                    const float ah = kYoloAnchors[si][a][1];
                    const float bw = (tw * 2.0f) * (tw * 2.0f) * aw;
                    const float bh = (th * 2.0f) * (th * 2.0f) * ah;

                    Cand c;
                    c.x1 = std::max(0.0f, cx - bw * 0.5f);
                    c.y1 = std::max(0.0f, cy - bh * 0.5f);
                    c.x2 = std::min(static_cast<float>(cfg.model_w), cx + bw * 0.5f);
                    c.y2 = std::min(static_cast<float>(cfg.model_h), cy + bh * 0.5f);
                    if (c.x2 - c.x1 < 1.0f || c.y2 - c.y1 < 1.0f) continue;
                    c.conf = conf;
                    c.cls = best_cls;
                    cands.push_back(c);
                }
            }
        }
    }

    if (cands.empty()) return dets;

    // 按类 NMS
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.conf > b.conf; });
    std::vector<unsigned char> removed(cands.size(), 0);
    std::vector<Cand> kept;
    kept.reserve(std::min(cands.size(), static_cast<size_t>(kYoloMaxDetections)));
    for (size_t i = 0; i < cands.size(); ++i) {
        if (removed[i]) continue;
        kept.push_back(cands[i]);
        if (static_cast<int>(kept.size()) >= kYoloMaxDetections) break;
        for (size_t j = i + 1; j < cands.size(); ++j) {
            if (removed[j] || cands[j].cls != cands[i].cls) continue;
            if (iou(cands[i], cands[j]) > cfg.iou_thres) removed[j] = 1;
        }
    }

    // letterbox 坐标 -> 源帧像素坐标
    dets.reserve(kept.size());
    for (const Cand& c : kept) {
        Detection d;
        d.x1 = (c.x1 - lb.pad_x) / lb.scale;
        d.y1 = (c.y1 - lb.pad_y) / lb.scale;
        d.x2 = (c.x2 - lb.pad_x) / lb.scale;
        d.y2 = (c.y2 - lb.pad_y) / lb.scale;
        d.x1 = std::min(std::max(d.x1, 0.0f), static_cast<float>(lb.src_w));
        d.y1 = std::min(std::max(d.y1, 0.0f), static_cast<float>(lb.src_h));
        d.x2 = std::min(std::max(d.x2, 0.0f), static_cast<float>(lb.src_w));
        d.y2 = std::min(std::max(d.y2, 0.0f), static_cast<float>(lb.src_h));
        if (d.x2 - d.x1 < 1.0f || d.y2 - d.y1 < 1.0f) continue;
        d.cls = c.cls;
        d.conf = c.conf;
        dets.push_back(d);
    }
    return dets;
}

}  // namespace edgecam
