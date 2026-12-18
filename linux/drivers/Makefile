# 外部内核模块（在 Buildroot 中用 M=$(PKG_BUILD_DIR) 调用，或在内核树外手动构建）
#
# 手动构建示例（需先准备 RK3588 内核构建目录）：
#   make -C /path/to/rk3588-kernel M=$PWD ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- modules
obj-m += gp7101_bl.o
obj-m += gx_touch.o
