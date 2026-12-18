#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
YOLOv5 -> ONNX (raw head) -> RKNN (RK3588) 转换脚本

与 edgecam 后处理的契约（必须保持一致）：
    模型有 3 个输出，NCHW float32：[1,255,80,80] / [1,255,40,40] / [1,255,20,20]
    通道 = anchor(3) * 85；每个 anchor 的 85 维 = [tx, ty, tw, th, obj, cls0..cls79]
    所有值均为 raw logits（未做 sigmoid、未做 grid/anchor 解码），由 CPU 后处理完成。
    输入为 1x3x640x640，图像为 RGB、uint8、0~255（mean=0, std=255 归一化在模型内完成）。

用法：
    # 1) 准备 RKNN-Toolkit2 环境（x86_64 Linux，python 3.8~3.10）
    #    pip install rknn-toolkit2==1.6.0  （或厂商提供的版本）
    # 2) 准备 Ultralytics YOLOv5 源码（用于加载 .pt）
    git clone https://github.com/ultralytics/yolov5
    # 3) 转换（fp16 模型，推荐先用它验证精度）
    python3 export_rknn.py --weights yolov5s.pt --yolov5-dir ./yolov5 \
        --output yolov5s_rk3588.rknn --target rk3588 --quantize none
    # 4) int8 量化（需要校准图片列表 calib.txt，每行一个图片路径）
    python3 export_rknn.py --weights yolov5s.pt --yolov5-dir ./yolov5 \
        --output yolov5s_rk3588_int8.rknn --target rk3588 --quantize int8 \
        --dataset calib.txt
"""
import argparse
import os
import sys


def parse_args():
    p = argparse.ArgumentParser(description="YOLOv5 -> RKNN for RK3588 (raw-logits contract)")
    p.add_argument("--weights", required=True, help="YOLOv5 .pt 权重，如 yolov5s.pt")
    p.add_argument("--yolov5-dir", default="", help="Ultralytics YOLOv5 源码目录（含 models/ 包）")
    p.add_argument("--output", default="yolov5s_rk3588.rknn", help="输出 .rknn 路径")
    p.add_argument("--target", default="rk3588", help="目标平台，默认 rk3588（也支持 rk3588s）")
    p.add_argument("--imgsz", type=int, default=640, help="模型输入尺寸，默认 640")
    p.add_argument("--quantize", choices=["none", "int8"], default="none",
                   help="none=fp16（默认，精度高）；int8=需要 --dataset 校准集")
    p.add_argument("--dataset", default="", help="int8 量化校准图片列表文件（每行一个路径）")
    p.add_argument("--keep-onnx", action="store_true", help="保留中间 ONNX 文件")
    return p.parse_args()


def load_yolov5(weights: str, repo_dir: str):
    if repo_dir:
        sys.path.insert(0, os.path.abspath(repo_dir))
    try:
        from models.experimental import attempt_load
    except Exception as exc:  # noqa: BLE001
        raise SystemExit(
            "导入 YOLOv5 失败: %s\n请先 git clone https://github.com/ultralytics/yolov5，"
            "并通过 --yolov5-dir 指定目录。" % exc
        )
    model = attempt_load(weights, map_location="cpu")
    model = model.float().eval()
    for p in model.parameters():
        p.requires_grad = False
    return model


def replace_detect_with_raw(model):
    """把 Detect 头替换为仅返回 3 个卷积分支 raw 输出的模块（去掉 sigmoid/网格解码）。"""
    import torch.nn as nn

    detect = model.model[-1]

    class RawDetect(nn.Module):
        def __init__(self, det):
            super().__init__()
            self.nl = det.nl
            self.m = det.m

        def forward(self, x):
            # x: 来自 neck 的 3 个特征图；self.m[i] 输出 [1, 3*(5+nc), H, W] 的 raw logits
            return tuple(self.m[i](x[i]) for i in range(self.nl))

    model.model[-1] = RawDetect(detect)
    return model


def export_onnx(model, imgsz: int, onnx_path: str):
    import torch

    dummy = torch.zeros(1, 3, imgsz, imgsz, dtype=torch.float32)
    with torch.no_grad():
        torch.onnx.export(
            model,
            dummy,
            onnx_path,
            opset_version=12,
            input_names=["images"],
            output_names=["p3", "p4", "p5"],
            do_constant_folding=True,
        )
    print("[export] ONNX saved:", onnx_path)


def convert_rknn(onnx_path: str, output: str, target: str, quantize: str, dataset: str):
    try:
        from rknn.api import RKNN
    except Exception as exc:  # noqa: BLE001
        raise SystemExit("导入 rknn.api 失败，请先安装 rknn-toolkit2: %s" % exc)

    if quantize == "int8" and (not dataset or not os.path.isfile(dataset)):
        raise SystemExit("int8 量化需要 --dataset 指定存在的校准图片列表文件")

    rknn = RKNN(verbose=True)
    # YOLOv5 期望 RGB、0~1 输入；输入为 uint8 0~255，均值 0 / 方差 255 做归一化
    rknn.config(
        mean_values=[[0, 0, 0]],
        std_values=[[255, 255, 255]],
        target_platform=target,
        optimization_level=3,
    )
    ret = rknn.load_onnx(model=onnx_path)
    if ret != 0:
        raise SystemExit("rknn.load_onnx 失败: %d" % ret)

    ret = rknn.build(do_quantization=(quantize == "int8"), dataset=(dataset if quantize == "int8" else None))
    if ret != 0:
        raise SystemExit("rknn.build 失败: %d" % ret)

    ret = rknn.export_rknn(output)
    if ret != 0:
        raise SystemExit("rknn.export_rknn 失败: %d" % ret)

    # 打印输入输出属性，核对与 C++ 后处理的契约：
    #   input : NCHW [1,3,640,640] UINT8
    #   output: 3 个 [1,255,80,80] / [1,255,40,40] / [1,255,20,20]（顺序可能不同，后处理按 stride 识别）
    try:
        rknn.accuracy_analysis(inputs=[], output_dir="./snapshot")  # 无设备时忽略
    except Exception:
        pass
    rknn.release()
    print("[export] RKNN saved:", output)


def main():
    args = parse_args()
    if args.imgsz % 32 != 0:
        raise SystemExit("--imgsz 必须是 32 的倍数")

    model = load_yolov5(args.weights, args.yolov5_dir)
    model = replace_detect_with_raw(model)

    onnx_path = os.path.splitext(args.output)[0] + ".onnx"
    export_onnx(model, args.imgsz, onnx_path)
    convert_rknn(onnx_path, args.output, args.target, args.quantize, args.dataset)

    if not args.keep_onnx:
        os.remove(onnx_path)
    print("[done] 将 %s 与 model/labels/coco_80.txt 部署到板端 /usr/share/edgecam/" % args.output)


if __name__ == "__main__":
    main()
