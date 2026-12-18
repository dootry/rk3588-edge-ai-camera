################################################################################
#
# edgecam-drivers -- GP7101 背光 + GX 触摸 out-of-tree 内核模块
#
################################################################################

EDGECAM_DRIVERS_VERSION = 1.0.0
EDGECAM_DRIVERS_SITE = $(BR2_EXTERNAL_EDGECAM_PATH)/../linux
EDGECAM_DRIVERS_SITE_METHOD = local
EDGECAM_DRIVERS_LICENSE = GPL-2.0

# 相对 _SITE（linux/）的模块目录：使用该目录下 Makefile 由内核 Kbuild 编译
EDGECAM_DRIVERS_MODULE_SUBDIRS = drivers

$(eval $(kernel-module))
$(eval $(generic-package))
