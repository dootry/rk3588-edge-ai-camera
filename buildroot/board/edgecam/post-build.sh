#!/bin/sh
# Buildroot post-build 脚本：$1 = $(TARGET_DIR)
# 做少量根文件系统收尾工作（不改动由外部包安装的文件内容）
set -e

TARGET_DIR="$1"

mkdir -p "${TARGET_DIR}/usr/share/edgecam"
mkdir -p "${TARGET_DIR}/var/log" "${TARGET_DIR}/var/run"

if [ -f "${TARGET_DIR}/etc/init.d/S99edgecam" ]; then
	chmod 0755 "${TARGET_DIR}/etc/init.d/S99edgecam"
fi

if [ ! -f "${TARGET_DIR}/usr/share/edgecam/yolov5s_rk3588.rknn" ]; then
	echo "WARN: 未找到 /usr/share/edgecam/yolov5s_rk3588.rknn"
	echo "      请运行 model/export_rknn.py 生成模型，并放到："
	echo "      model/yolov5s_rk3588.rknn（由 edge-ai-camera 包自动安装）"
	echo "      或 board/edgecam/rootfs-overlay/usr/share/edgecam/"
fi

exit 0
