################################################################################
#
# edge-ai-camera -- 业务应用 edgecam（V4L2 + RKMPP + RGA + RKNN + DRM）
#
################################################################################

EDGE_AI_CAMERA_VERSION = 1.0.0
EDGE_AI_CAMERA_SITE = $(BR2_EXTERNAL_EDGECAM_PATH)/../app
EDGE_AI_CAMERA_SITE_METHOD = local
EDGE_AI_CAMERA_LICENSE = MIT
EDGE_AI_CAMERA_MODEL_DIR = $(BR2_EXTERNAL_EDGECAM_PATH)/../model

# 交叉编译（app/Makefile 的 hw 目标）
define EDGE_AI_CAMERA_BUILD_CMDS
	$(TARGET_MAKE_ENV) $(MAKE) -C $(@D) hw \
		CXX="$(TARGET_CXX)" \
		CXXFLAGS="$(TARGET_CFLAGS)" \
		LDFLAGS="$(TARGET_LDFLAGS)" \
		SYSROOT="$(STAGING_DIR)" \
		EDGECAM_LIBS="-lrknnrt -lrockchip_mpp -lrga -ldrm"
endef

define EDGE_AI_CAMERA_INSTALL_TARGET_CMDS
	$(INSTALL) -D -m 0755 $(@D)/build/edgecam_hw $(TARGET_DIR)/usr/bin/edgecam
	$(INSTALL) -D -m 0644 $(EDGE_AI_CAMERA_MODEL_DIR)/labels/coco_80.txt \
		$(TARGET_DIR)/usr/share/edgecam/coco_80.txt
	if [ -f $(EDGE_AI_CAMERA_MODEL_DIR)/yolov5s_rk3588.rknn ]; then \
		$(INSTALL) -D -m 0644 $(EDGE_AI_CAMERA_MODEL_DIR)/yolov5s_rk3588.rknn \
			$(TARGET_DIR)/usr/share/edgecam/yolov5s_rk3588.rknn; \
	else \
		printf "WARN: 未找到 model/yolov5s_rk3588.rknn，请先运行 model/export_rknn.py 生成\n"; \
	fi
endef

$(eval $(generic-package))
