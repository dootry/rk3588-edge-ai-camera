#!/usr/bin/env bash
# 构建脚本：
#   scripts/build.sh sim   主机模拟构建 + 单元测试（默认）
#   scripts/build.sh hw    RK3588 交叉编译
#
# 交叉编译所需环境变量：
#   CROSS_COMPILE  交叉前缀，默认 aarch64-buildroot-linux-gnu-
#   SYSROOT        Buildroot sysroot 路径（包含 usr/include、usr/include/rknn、usr/lib）
# 示例：
#   CROSS_COMPILE=aarch64-buildroot-linux-gnu- \
#   SYSROOT=~/rk3588-sdk/buildroot/output/rockchip_rk3588/host/aarch64-buildroot-linux-gnu/sysroot \
#   scripts/build.sh hw
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MODE="${1:-sim}"

case "$MODE" in
	sim)
		make -C "$ROOT" test
		make -C "$ROOT" sim
		echo
		echo "构建完成，运行模拟流水线："
		echo "  cd $ROOT/app && ./build/edgecam_sim --mode sim --frames 24 \\"
		echo "      --labels ../model/labels/coco_80.txt --dump-dir out"
		;;
	hw)
		: "${CROSS_COMPILE:=aarch64-buildroot-linux-gnu-}"
		if [ -z "${SYSROOT:-}" ]; then
			echo "错误：请设置 SYSROOT 为 Buildroot sysroot 路径" >&2
			exit 1
		fi
		make -C "$ROOT/app" hw \
			CXX="${CROSS_COMPILE}g++" \
			SYSROOT="$SYSROOT"
		echo "交叉编译完成: $ROOT/app/build/edgecam_hw"
		;;
	*)
		echo "用法: $0 [sim|hw]" >&2
		exit 1
		;;
esac
