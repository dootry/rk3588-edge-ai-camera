#!/bin/sh
# 触摸标定脚本（在 RK3588 目标板上运行）
#
# 作用：调用 tslib 的 ts_calibrate 完成 5 点标定，生成 /etc/pointercal。
# edgecam 启动时读取 /etc/pointercal（7 个整数 a b c d e f s）做坐标变换：
#   x' = (a*x + b*y + c) / s
#   y' = (d*x + e*y + f) / s
#
# 用法：
#   TSLIB_TSDEVICE=/dev/input/event2 sh calibrate_touch.sh
# 标定时请按屏幕提示依次点击 5 个十字光标中心（尽量用触控笔/细指尖）。
set -e

TSDEV="${TSLIB_TSDEVICE:-/dev/input/event2}"

export TSLIB_TSDEVICE="$TSDEV"
export TSLIB_CALIBFILE="${TSLIB_CALIBFILE:-/etc/pointercal}"
export TSLIB_CONFFILE="${TSLIB_CONFFILE:-/etc/ts.conf}"
export TSLIB_PLUGINDIR="${TSLIB_PLUGINDIR:-/usr/lib/ts}"
export TSLIB_CONSOLEDEVICE="${TSLIB_CONSOLEDEVICE:-none}"
export TSLIB_FBDEVICE="${TSLIB_FBDEVICE:-/dev/fb0}"

if [ ! -c "$TSDEV" ]; then
	echo "错误：触摸设备 $TSDEV 不存在，请确认触摸驱动加载成功且 event 号正确" >&2
	echo "提示：cat /proc/bus/input/devices | grep -A5 -i touch" >&2
	exit 1
fi

if ! command -v ts_calibrate >/dev/null 2>&1; then
	echo "错误：未找到 ts_calibrate，请在 Buildroot 中启用 tslib（BR2_PACKAGE_TSLIB=y）" >&2
	exit 1
fi

if [ ! -f "$TSLIB_CONFFILE" ]; then
	cat > "$TSLIB_CONFFILE" <<'EOF'
module_raw input
module pthres pmin=1
module variance delta=30
module dejitter delta=100
module linear
EOF
fi

echo "请按屏幕提示点击 5 个十字光标完成标定..."
ts_calibrate

if [ -f "$TSLIB_CALIBFILE" ]; then
	echo "标定完成，$TSLIB_CALIBFILE 内容："
	cat "$TSLIB_CALIBFILE"
	echo
	echo "重启 edgecam 使标定生效：/etc/init.d/S99edgecam restart"
else
	echo "标定失败：未生成 $TSLIB_CALIBFILE" >&2
	exit 1
fi
