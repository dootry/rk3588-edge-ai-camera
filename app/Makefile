# RK3588 Edge AI Camera 应用 Makefile
#
#   make sim     主机端模拟构建（不依赖 RK SDK，用于验证流水线逻辑）
#   make test    编译并运行后处理单元测试
#   make hw      RK3588 交叉编译（需 SYSROOT 与 RKNN/MPP/RGA/libdrm）
#
# 交叉编译示例：
#   make hw CXX=aarch64-buildroot-linux-gnu-g++ \
#       SYSROOT=/opt/rk3588-sdk/buildroot/output/rockchip_rk3588/host/aarch64-buildroot-linux-gnu/sysroot
CXX ?= g++
CXXFLAGS ?= -O2 -g
WARN := -Wall -Wextra -Wno-unused-parameter
STD := -std=c++17
INC := -Iinclude -Iinclude/edgecam

CORE_SRC := src/main.cpp src/config.cpp src/buffer_pool.cpp src/pipeline.cpp \
            src/npu_scheduler.cpp src/yolo_postprocess.cpp src/overlay.cpp \
            src/hw_backend.cpp
SIM_SRC := $(CORE_SRC) src/sim/sim_backend.cpp
HW_SRC := $(CORE_SRC) \
          src/hw/dma_allocator.cpp src/hw/v4l2_source.cpp src/hw/mpp_decoder.cpp \
          src/hw/rga_processor.cpp src/hw/drm_display.cpp src/hw/touch_input.cpp \
          src/hw/rknn_core.cpp

HEADERS := $(wildcard include/edgecam/*.h) $(wildcard src/hw/*.h)
BUILD := build
SIM_BIN := $(BUILD)/edgecam_sim
HW_BIN := $(BUILD)/edgecam_hw
TEST_BIN := $(BUILD)/test_postprocess

# 交叉编译参数（SYSROOT 为空时使用系统路径，适用于板端本机编译）
SYSROOT ?=
HW_INC := $(if $(SYSROOT),-I$(SYSROOT)/usr/include -I$(SYSROOT)/usr/include/rknn)
HW_LIBDIR := $(if $(SYSROOT),-L$(SYSROOT)/usr/lib -L$(SYSROOT)/usr/lib64)
EDGECAM_LIBS ?= -lrknnrt -lrockchip_mpp -lrga -ldrm

.PHONY: all sim hw test clean
all: sim

sim: $(SIM_BIN)

$(SIM_BIN): $(SIM_SRC) $(HEADERS)
	@mkdir -p $(BUILD)
	$(CXX) $(STD) $(WARN) $(CXXFLAGS) $(INC) -DEDGECAM_ENABLE_HW=0 -o $@ $(SIM_SRC) $(LDFLAGS)

hw: $(HW_BIN)

$(HW_BIN): $(HW_SRC) $(HEADERS)
	@mkdir -p $(BUILD)
	$(CXX) $(STD) $(WARN) $(CXXFLAGS) $(INC) $(HW_INC) -DEDGECAM_ENABLE_HW=1 \
		-o $@ $(HW_SRC) $(LDFLAGS) $(HW_LIBDIR) $(EDGECAM_LIBS)

test: $(TEST_BIN)
	./$(TEST_BIN)

$(TEST_BIN): tests/test_postprocess.cpp src/yolo_postprocess.cpp $(HEADERS)
	@mkdir -p $(BUILD)
	$(CXX) $(STD) $(WARN) $(CXXFLAGS) $(INC) -o $@ tests/test_postprocess.cpp src/yolo_postprocess.cpp

clean:
	rm -rf $(BUILD) out
