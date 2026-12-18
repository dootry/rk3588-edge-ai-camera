# RK3588 Edge AI Camera

基于 RK3588 的边缘 AI 摄像头系统：**V4L2(MIPI CSI) → RKMPP 硬解 H.265 → dma-buf 零拷贝 → RGA(CSC/缩放/旋转) → MIPI DSI 显示 + RKNN 三核 YOLOv5 推理 → OSD 叠加**，附带 GP7101 背光与 GT911/GX 触摸 I2C 驱动、设备树、Buildroot external tree、部署与标定脚本。

应用层可在 **主机模拟模式（sim）** 下完整编译运行（无需 RK 硬件 / SDK），用于验证流水线、线程调度、后处理与画面叠加；硬件后端（hw）用同一套接口实现，交叉编译后跑在 RK3588 板上。

---

## 1. 数据流总览

```
 ┌──────────────┐  码流包    ┌──────────────┐  NV12 dma-buf  ┌───────────────────────────┐
 │ V4L2 / CSI   │──────────▶│ RKMPP 硬解   │───────────────▶│        RGA 硬件 (im2d)     │
 │ /dev/video0  │  (HEVC/H264)│ (MPP_DEC)    │   零拷贝 fd     │  CSC + resize + rotate    │
 └──────────────┘           └──────────────┘                └───────┬───────────────┬───┘
                                                                    │ 显示分支       │ NPU 分支
                                                       BGRA8888 / XRGB8888     640×640 RGB888 letterbox
                                                                    ▼               ▼
                                                     ┌────────────────────┐  ┌─────────────────────┐
                                                     │ DRM KMS (PRIME fd) │  │ NPU 调度器 3 核     │
                                                     │ + OSD 检测框/触摸十字│  │ core0/1/2 各一线程  │
                                                     └────────────────────┘  │ rknn_run → raw logits│
                                                                             └──────────┬──────────┘
                                                                                        ▼
                                                                           CPU 后处理 (解码/NMS/
                                                                           reverse-letterbox)
```

- 解码输出、RGA 输入输出、NPU 输入全部是 **dma-buf fd**：MPP 的 `MPP_BUFFER_TYPE_DRM` 帧缓冲 → RGA `importbuffer_fd` → DRM `drmPrimeFDToHandle + drmModeAddFB2` / RKNN `rknn_create_mem_from_fd`，主循环不做像素拷贝（详见 `docs/04-zero-copy-and-npu.md`）。
- 触摸事件走 input 子系统 + `/etc/pointercal`，OSD 在显示缓冲上直接绘制。
- 板级：GP7101 背光（I2C 0x58）与 GX 触摸（I2C 0x5D/0x14 可选）均为 out-of-tree 模块，设备树见 `linux/dts/rk3588-edge-ai-camera.dtsi`。

## 2. 需求与实现对应

| 需求 | 实现位置 | 说明 |
|---|---|---|
| ① V4L2 采集 + RKMPP H.265 解码 NV12 | `app/src/hw/v4l2_source.cpp`、`app/src/hw/mpp_decoder.cpp` | V4L2 single-plane MMAP 采集；MPP 解码输出 `MPP_BUFFER_TYPE_DRM`，`mpp_buffer_get_fd()` 暴露 dma-buf |
| ① dma-buf 零拷贝（解码/RGA/NPU） | `app/src/hw/dma_allocator.cpp`、`rga_processor.cpp`、`drm_display.cpp`、`rknn_core.cpp` | dma-heap 分配 + fd 导入；MPP 帧通过 `BufferPtr` 自定义 deleter 延迟 `mpp_frame_deinit` |
| ② RGA CSC/缩放/旋转 + 分流 | `app/src/hw/rga_processor.cpp`、`app/src/pipeline.cpp` | `imfill` + `improcess`，一路送 DRM 显示（支持 `--rotation 0/90/180/270`），一路 letterbox 640×640 RGB888 送 NPU |
| ② MIPI 屏显示 + OSD | `app/src/hw/drm_display.cpp`、`app/src/overlay.cpp` | DRM legacy KMS：首帧 `SetCrtc`，之后 `PageFlip`+vblank 事件；CPU 写显示 dma-buf 映射地址画框与触摸十字 |
| ② RKNN + YOLOv5 + NPU 多核按帧调度 | `app/src/hw/rknn_core.cpp`、`app/src/npu_scheduler.cpp`、`app/src/yolo_postprocess.cpp` | 每核独立 RKNN ctx（`RKNN_NPU_CORE_0/1/2`）与独立输入 dma-buf；空闲核轮询领取帧，推理与后处理在 worker 线程完成 |
| ③ Buildroot 集成 | `buildroot/` | external tree（`BR2_EXTERNAL`）：`edgecam-drivers`（内核模块）+ `edge-ai-camera`（应用与模型/标签）+ rootfs overlay + defconfig |
| ③ GP7101 背光驱动 | `linux/drivers/gp7101_bl.c` | `backlight` 子系统，`update_status` 写寄存器 0x03（8-bit PWM） |
| ③ 触摸 I2C 驱动 | `linux/drivers/gx_touch.c` | GT911 兼容协议，input MT protocol B（5 点），DT 配置 swap/invert/尺寸 |
| ③ 设备树 | `linux/dts/rk3588-edge-ai-camera.dtsi` | `&i2c4` 下背光/触摸节点 + `&dsi` 面板节点（含 **需按板卡核对的占位值**，见 `docs/03` §3） |
| ③ 触摸标定与显示联调 | `scripts/calibrate_touch.sh`、`app/src/hw/touch_input.cpp` | `ts_calibrate` 5 点标定生成 `/etc/pointercal`；应用按 7 参数仿射映射到显示坐标 |
| ④ U-Boot → 内核 → 根文件系统 → 应用 | `buildroot/`、`docs/02-build-and-bringup.md` | 启动链路、模块自动加载（`S20edgecam-modules`）、服务脚本（`S99edgecam`）与逐级验收命令 |

## 3. 目录结构

```
rk3588-edge-ai-camera/
├── Makefile                     # 顶层代理：make sim / test / hw / clean
├── app/
│   ├── Makefile                 # sim（主机）/ hw（交叉）/ test
│   ├── include/edgecam/         # 公共头：config/types/backend/buffer_pool/npu_scheduler/pipeline/postprocess/overlay
│   ├── src/
│   │   ├── main.cpp config.cpp buffer_pool.cpp pipeline.cpp npu_scheduler.cpp
│   │   ├── yolo_postprocess.cpp overlay.cpp hw_backend.cpp
│   │   ├── hw/                  # 硬件后端：dma_allocator / v4l2_source / mpp_decoder / rga_processor / drm_display / rknn_core / touch_input
│   │   └── sim/sim_backend.cpp  # 主机模拟后端：合成码流/图像、CPU 版 RGA、合成推理输出、BMP 落盘
│   └── tests/test_postprocess.cpp  # 后处理单元测试（letterbox/解码/NMS/多尺度）
├── linux/
│   ├── drivers/                 # gp7101_bl.c、gx_touch.c、Makefile（out-of-tree 模块）
│   └── dts/rk3588-edge-ai-camera.dtsi
├── buildroot/
│   ├── external.desc / external.mk / Config.in
│   ├── package/edgecam-drivers/     # 内核模块包
│   ├── package/edge-ai-camera/      # 应用包（安装 edgecam、模型、标签）
│   ├── board/edgecam/               # post-build.sh + rootfs-overlay（init 脚本、默认参数）
│   └── configs/rk3588_edgecam_defconfig
├── model/
│   ├── export_rknn.py           # YOLOv5(.pt) → 去 Detect 头 ONNX → RKNN（raw logits 契约）
│   └── labels/coco_80.txt
├── scripts/
│   ├── build.sh                 # sim / hw 构建
│   ├── deploy.sh                # scp 部署 + 重启服务
│   └── calibrate_touch.sh       # 板端 tslib 触摸标定
└── docs/                        # 架构、构建与 bring-up、驱动与 DTS、零拷贝与 NPU、模型与标定
```

## 4. 快速开始（主机模拟，已实测）

环境：Linux / Windows(MinGW-w64) + g++（C++17）、make；无需 RK SDK。

```bash
cd rk3588-edge-ai-camera
make test        # 后处理单元测试
make sim         # 生成 app/build/edgecam_sim
./app/build/edgecam_sim --mode sim --frames 24 --labels model/labels/coco_80.txt \
    --dump-dir app/out --bench
```

本机（Windows MinGW g++ 13.2）实测：

- `make test` → `ALL TESTS PASSED`（letterbox 3 组比例、单/多目标解码与 reverse-letterbox、按类 NMS、多尺度、异常张量忽略）；
- 24 帧模拟运行：`处理帧数 24 / 1.11 s / 21.6 fps`（含启动与收尾），NPU 三核 `core0=8 core1=8 core2=8`，
  平均 `infer 15.11 ms/帧`、`post 0.83 ms/帧`，RGA 显示分支 `3.28 ms/帧`、NPU 预处理 `2.30 ms/帧`（均为 CPU 模拟耗时，仅验证逻辑与调度）；
- 输出 BMP（`app/out/frame_00000.bmp` 等）：模拟画面为深灰底 + 橙色移动矩形 + 中心十字；OSD 上应出现红色 `person` 框跟随橙色矩形、黄色 `car` 框固定在画面中，以及白色触摸十字。加 `--rotation 90 --dump-dir app/out_rot90` 可验证旋转后的显示与框位置映射。

常用参数见 `edgecam_sim --help`（帧率、分辨率、旋转、核数、阈值、转储间隔、`--no-npu/--no-display/--no-touch` 等）。

## 5. 交叉编译与 Buildroot

### 5.1 单独交叉编译（需要 RK3588 Buildroot SDK 的 sysroot）

```bash
CROSS_COMPILE=aarch64-buildroot-linux-gnu- \
SYSROOT=/path/to/buildroot/output/rockchip_rk3588/host/aarch64-buildroot-linux-gnu/sysroot \
scripts/build.sh hw
# 等价于：
# make -C app hw CXX=aarch64-buildroot-linux-gnu-g++ SYSROOT=<sysroot>
```

依赖 sysroot 中：`librknnrt`、`librockchip_mpp`（`rockchip_mpp`）、`librga`、`libdrm` 及其头文件（`rknn_api.h`、`rk_mpi.h`、`im2d.h`、`RgaUtils.h`、`xf86drm.h` 等）。产物 `app/build/edgecam_hw`，部署为板端 `/usr/bin/edgecam`。

### 5.2 集成进 Buildroot（external tree）

```bash
# 在 Rockchip vendor SDK 的 buildroot 目录下：
make BR2_EXTERNAL=/path/to/rk3588-edge-ai-camera/buildroot rk3588_edgecam_defconfig
make menuconfig    # 确认 External options 中两项已选，并按板卡选 defconfig 基础配置
make
```

详见 `docs/02-build-and-bringup.md` §4（含与 vendor SDK 合用时的注意点：内核版本、DSI 面板节点需合并进板级 dts、模型文件需先生成再打包）。

### 5.3 板端部署（已烧录带 ssh 的镜像时）

```bash
# 先生成模型（见第 6 节）并完成 scripts/build.sh hw
BOARD_IP=192.168.1.100 scripts/deploy.sh
```

## 6. 模型准备

```bash
python3 model/export_rknn.py --weights yolov5s.pt --yolov5-dir ./yolov5 \
    --output model/yolov5s_rk3588.rknn --target rk3588 --quantize none
```

需要 x86_64 Linux + `rknn-toolkit2` + YOLOv5 源码；输出契约（3 个 raw-logits 张量 `[1,255,80/40/20,80/40/20]`，输入 640×640 RGB uint8）与命令行细节见 `docs/05-model-and-calibration.md`。生成后放进 `model/` 即随 Buildroot 包安装到 `/usr/share/edgecam/`，或单独 `scp` 到板端并用 `--model` 指定。

## 7. 板端 Bring-up 顺序（摘要）

完整命令与判定标准见 `docs/02-build-and-bringup.md` §6：

1. `i2cdetect` 确认 0x58（背光）、0x5d（触摸）；
2. 背光模块亮屏（`/sys/class/backlight/gp7101-backlight/`）；
3. DRM 点亮 MIPI DSI 面板（`modetest`）；
4. 触摸事件（`evtest`/`hexdump`）→ `calibrate_touch.sh` 标定；
5. `edgecam --mode hw --no-npu --no-touch` 验证 V4L2+MPP+RGA+DRM；
6. `edgecam --mode hw --no-display --no-touch --npu-cores 1|2|3` 验证 RKNN 单核/三核；
7. 整机：`S20edgecam-modules` + `S99edgecam`，观察 `/var/log/edgecam.log` 的 `[infer]` 与 `[stat]`。

## 8. 验证状态与注意事项（重要）

| 部分 | 当前状态 |
|---|---|
| 后处理、配置解析、缓冲池、调度器、Pipeline 逻辑、模拟后端 | ✅ 已在本机编译、单测与端到端模拟运行验证（含旋转与多核负载均衡） |
| 硬件后端（V4L2 / MPP / RGA / DRM / RKNN / touch） | ⚠️ 代码已按 Rockchip 公开 API 实现，但**本机无 aarch64 交叉工具链与 RK SDK，尚未在真实 RK3588 上编译运行**；首次交叉编译时可能需要按 SDK 版本微调少量头文件/API（如 MPP 帧标志、RGA `im2d` 头路径、RKNN runtime 版本 ≥ 1.5.0） |
| 内核模块 `gp7101_bl.c` / `gx_touch.c` | ⚠️ 按内核 5.10/6.1 与 6.3+ 的 probe 签名分支编写，未在目标内核树编译；如遇 `i2c_driver`/`backlight` API 差异请以目标 SDK 头文件为准 |
| 设备树 `rk3588-edge-ai-camera.dtsi` | ⚠️ I2C 地址、GPIO 组号/引脚、DSI 面板时序与初始化序列、供电/复位 GPIO、lane 数等为**通用参考值/占位**，必须按实际原理图与屏厂规格核对（占位清单见 `docs/03-drivers-and-dts.md` §3） |
| 模型 | ⚠️ 仓库不含 `.rknn` 权重（体积与版权原因），需用 `model/export_rknn.py` 自行转换；类别数与 `Config::cls_num`、anchors 的对齐见 `docs/05` §1.5 |

其它说明：

- 采集侧假设 V4L2 节点每次 `DQBUF` 产出一个完整访问单元（含参数集的帧）；若前端输出的是裸流或分包，需要采集驱动/硬件编码器按帧打包，或在 `V4l2Source` 中做拼包。
- 当前为单显示缓冲（`Display` 池大小 3，但 `present` 同步等 vblank/flip 完成），主循环在 30fps 下足够；更高帧率可按 `docs/04` §5 改为异步 flip 双缓冲。
- 触摸与显示旋转同时使用时，先按面板安装方向配置 dts 并重新标定，确认 OSD 十字与手指重合（见 `docs/05` §2.4）。
- `app/out/`、`app/out_rot90/` 是模拟输出（BMP）与构建目录，已在 `.gitignore` 中忽略。

## 9. 文档索引

| 文档 | 内容 |
|---|---|
| `docs/01-architecture.md` | 系统架构、模块与接口、dma-buf 所有权、线程模型、YOLOv5 输出契约、配置项 |
| `docs/02-build-and-bringup.md` | 依赖、主机模拟、交叉编译、Buildroot 集成、烧录与启动链路、逐步 bring-up 与排查表 |
| `docs/03-drivers-and-dts.md` | GP7101 背光与 GX 触摸协议/驱动/设备树、DTS 占位值清单、模块编译加载 |
| `docs/04-zero-copy-and-npu.md` | dma-buf 零拷贝链路、MPP/RGA/DRM/RKNN 关键代码要点、多核调度状态机、后处理与 OSD 映射、优化方向 |
| `docs/05-model-and-calibration.md` | YOLOv5→RKNN 转换与检查、自定义类别/尺寸、触摸标定步骤与 `pointercal` 格式 |
