#!/usr/bin/env bash
# 将 edgecam 二进制、模型、标签与启动脚本部署到目标板（需板端开启 ssh/scp）
#
# 用法：
#   BOARD_IP=192.168.1.100 BOARD_USER=root scripts/deploy.sh
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BOARD_IP="${BOARD_IP:-192.168.1.100}"
BOARD_USER="${BOARD_USER:-root}"
TARGET="${BOARD_USER}@${BOARD_IP}"

BIN="$ROOT/app/build/edgecam_hw"
MODEL="$ROOT/model/yolov5s_rk3588.rknn"
LABELS="$ROOT/model/labels/coco_80.txt"
INIT="$ROOT/buildroot/board/edgecam/rootfs-overlay/etc/init.d/S99edgecam"
DEFAULT="$ROOT/buildroot/board/edgecam/rootfs-overlay/etc/default/edgecam"
MODINIT="$ROOT/buildroot/board/edgecam/rootfs-overlay/etc/init.d/S20edgecam-modules"

if [ ! -x "$BIN" ]; then
	echo "错误：未找到 $BIN，请先执行 scripts/build.sh hw" >&2
	exit 1
fi

echo "==> 创建板端目录"
ssh "$TARGET" 'mkdir -p /usr/bin /usr/share/edgecam /etc/init.d /etc/default /lib/modules'

echo "==> 拷贝文件到 $TARGET"
scp "$BIN" "$TARGET:/usr/bin/edgecam"
scp "$LABELS" "$TARGET:/usr/share/edgecam/coco_80.txt"
scp "$INIT" "$TARGET:/etc/init.d/S99edgecam"
scp "$MODINIT" "$TARGET:/etc/init.d/S20edgecam-modules"
scp "$DEFAULT" "$TARGET:/etc/default/edgecam"
if [ -f "$MODEL" ]; then
	scp "$MODEL" "$TARGET:/usr/share/edgecam/yolov5s_rk3588.rknn"
else
	echo "WARN: 未找到 $MODEL（先用 model/export_rknn.py 生成）" >&2
fi

echo "==> 设置权限并重启业务服务"
# 说明：内核模块 .ko 需已通过 Buildroot 镜像安装；若手工升级，可自行 scp 后 insmod。
ssh "$TARGET" 'chmod +x /usr/bin/edgecam /etc/init.d/S99edgecam /etc/init.d/S20edgecam-modules; sync; /etc/init.d/S99edgecam restart; sleep 1; tail -n 20 /var/log/edgecam.log 2>/dev/null || true'
