# 02 · 构建、Buildroot 集成与板级 Bring-up

## 1. 环境与依赖

### 1.1 主机端（无硬件验证）
- g++ ≥ 9（支持 C++17）、make；Windows/MinGW 与 Linux 均可。
- 无需 RK SDK。`make test` 跑后处理单元测试，`make sim` 跑整条模拟流水线并输出 BMP。

### 1.2 RK3588 目标端
| 组件 | 建议版本 | 说明 |
|---|---|---|
| RK3588 vendor Linux 内核 | 5.10 / 6.1（Rockchip SDK） | 需启用 DRM/Rockchip DSI、V4L2、I2C、dma-heap、RKNPU 驱动 |
| RKNN Runtime (`librknnrt.so`) | ≥ 1.5.0（推荐 1.5.x/1.6.x） | `rknn_set_core_mask`、`rknn_create_mem_from_fd` 需要 |
| Rockchip MPP (`librockchip_mpp.so`) | 与内核 RKMPP 匹配 | `MPP_BUFFER_TYPE_DRM`、`mpp_buffer_get_fd` |
| librga (`librga.so`) | 2.x（含 im2d API） | `im2d.h` / `RgaUtils.h` |
| libdrm | ≥ 2.4.89 | `drmModeAddFB2` / `drmPrimeFDToHandle` |
| tslib | 1.22+ | 触摸标定 `ts_calibrate`（Buildroot `BR2_PACKAGE_TSLIB`） |

> 交叉编译时头文件搜索顺序：`$SYSROOT/usr/include`、`$SYSROOT/usr/include/rknn`（`rknn_api.h` 所在处）。
> 若 SDK 的 `rknn_api.h` 位于 `usr/include/rknn/`，已默认包含；Rockchip MPP 头文件按 `<rockchip/rk_mpi.h>` 包含。

## 2. 主机模拟构建与运行

```bash
cd rk3588-edge-ai-camera
make test            # 后处理单元测试（letterbox / 解码 / NMS）
make sim             # 生成 app/build/edgecam_sim
cd app
./build/edgecam_sim --mode sim --frames 24 --fps 60 \
    --labels ../model/labels/coco_80.txt --dump-dir out --dump-every 8
```

模拟后端的行为：
- `SimSource` 以 `--fps` 节拍产出携带 seq 的伪码流包；
- `SimDecoder` 生成 1280×720 NV12 合成画面：深色背景、参考十字线、一个橙色移动矩形（作为 person 目标）；
- `SimRga` 用 CPU 做与 RGA 等价的 CSC/缩放/旋转/填充，验证 letterbox 与旋转坐标映射；
- `SimNpuCore` 以 2~3ms/帧模拟推理，输出符合契约的 raw logits：一个跟随橙色矩形的 person 框 +
  一个固定的 car 框（多尺度、多类别）；
- `SimDisplay` 每 `--dump-every` 帧保存一张 `frame_XXXXX.bmp`（BGRA→BGR24，可直接用图片查看器打开）；
- `SimTouch` 生成绕屏幕中心移动的触摸点，OSD 上显示白色十字；
- 结束时打印吞吐、各分支 RGA 耗时、每核处理帧数、推理/后处理平均耗时。

### 2.1 主机实测结果（MinGW g++ 13.2，Windows）

```
$ make test
ALL TESTS PASSED

$ ./build/edgecam_sim --mode sim --frames 24 --fps 60 --dump-dir out --dump-every 8
处理帧数         : 24
总耗时 / 平均帧率: 0.57 s / 42.4 fps        （受模拟 RGA 的 CPU 像素循环限制，非真实性能）
RGA 显示分支     : 3.03 ms/帧 (NV12 -> BGRA, 缩放+旋转)
RGA NPU 预处理   : 2.29 ms/帧 (letterbox 640x640 RGB888)
NPU 完成推理帧数 : 24
NPU 各核处理帧数 : core0=8 core1=8 core2=8   （按帧 round-robin，三核均衡）
NPU 平均耗时     : infer 15.19 ms/帧, 后处理 0.86 ms/帧
```

`--rotation 90` 的模拟运行同样验证通过：`out_rot90/frame_00011.bmp` 中画面旋转 90°，
检测框（person 红框、car 黄框）与旋转后的目标位置对齐（检测结果滞后 1~2 帧属正常流水线延迟）。
注：`out/`、`out_rot90/` 为运行产物，不随仓库提交。

## 3. RK3588 交叉编译

```bash
export CROSS_COMPILE=aarch64-buildroot-linux-gnu-
export SYSROOT=<sdk>/buildroot/output/rockchip_rk3588/host/aarch64-buildroot-linux-gnu/sysroot
scripts/build.sh hw
# 等价于：
make -C app hw CXX=${CROSS_COMPILE}g++ SYSROOT=$SYSROOT
```

产物：`app/build/edgecam_hw`，链接 `-lrknnrt -lrockchip_mpp -lrga -ldrm`。
若库不在 sysroot 默认路径，可覆盖 `EDGECAM_LIBS="-L... -lrknnrt ..."`。

## 4. Buildroot 集成（external tree）

本仓库的 `buildroot/` 是一个 `BR2_EXTERNAL` 外部树，提供：

| 包 | 作用 |
|---|---|
| `edgecam-drivers` | 用内核 Kbuild 编译 `gp7101_bl.ko`、`gx_touch.ko`，安装到 `/lib/modules/<ver>/extra/` |
| `edge-ai-camera` | 交叉编译 `edgecam_hw` → `/usr/bin/edgecam`，安装标签/模型到 `/usr/share/edgecam/` |

外加板级 overlay：
- `/etc/init.d/S20edgecam-modules`：`modprobe gp7101_bl; modprobe gx_touch`
- `/etc/init.d/S99edgecam`：读取 `/etc/default/edgecam` 启动业务程序，日志 `/var/log/edgecam.log`
- `/etc/default/edgecam`：启动参数（设备节点、分辨率、NPU 核数等，按板卡修改）
- `/usr/share/edgecam/README.txt`

### 4.1 与 Rockchip vendor SDK 一起使用

```bash
cd <sdk>/buildroot
# 1) 先用 vendor 配置打底（包含 kernel 6.1、U-Boot、RKNPU/MPP/librga 等）
make rockchip_rk3588_defconfig
# 2) 引入本仓库 external tree 并进入 menuconfig
make BR2_EXTERNAL=<repo>/rk3588-edge-ai-camera/buildroot menuconfig
#    External options  --->
#        [*] edgecam out-of-tree kernel drivers
#        [*] edge-ai-camera (RK3588 V4L2/MPP/RGA/RKNN pipeline app)
#    并确认：
#        Root filesystem -> /usr/share/edgecam 目录及 overlay 指向
#        $(BR2_EXTERNAL_EDGECAM_PATH)/board/edgecam/rootfs-overlay
# 3) 保存并编译
make savedefconfig
make
```

或者把 `buildroot/configs/rk3588_edgecam_defconfig` 里 `BR2_PACKAGE_EDGECAM_DRIVERS` /
`BR2_PACKAGE_EDGE_AI_CAMERA` / `BR2_ROOTFS_OVERLAY` / `BR2_ROOTFS_POST_BUILD_SCRIPT` 四组配置
合并进 vendor `.config`，再 `make BR2_EXTERNAL=... olddefconfig && make`。

> `BR2_EXTERNAL` 指向本仓库的 `buildroot/` 目录（不是仓库根目录）。external.mk 通过
> `$(BR2_EXTERNAL_EDGECAM_PATH)/../linux` 与 `../app`、`../model` 找到源码。
> `edge-ai-camera` 的 Config.in 已 `select BR2_PACKAGE_LIBDRM` 与 `BR2_PACKAGE_TSLIB`；
> 若 vendor 树中包名不同（如 `rockchip-mpp`、`rknpu2`、`librga`），请确认它们已启用。

### 4.2 设备树与内核配置

1. 将 `linux/dts/rk3588-edge-ai-camera.dtsi` 复制到内核
   `arch/arm64/boot/dts/rockchip/`，在板级 dts（如 `rk3588s-evb1-lp4x-v10.dts`）末尾
   `#include "rk3588-edge-ai-camera.dtsi"`；按 `docs/03-drivers-and-dts.md` 修改占位资源。
2. 内核配置确认（`make linux-menuconfig`）：
   ```
   CONFIG_DRM=y, CONFIG_DRM_ROCKCHIP=y, CONFIG_ROCKCHIP_DW_MIPI_DSI=y, CONFIG_DRM_PANEL_SIMPLE=y
   CONFIG_I2C_RK3X=y, CONFIG_BACKLIGHT_CLASS_DEVICE=y, CONFIG_INPUT_EVDEV=y, CONFIG_INPUT_MT=y
   CONFIG_VIDEO_ROCKCHIP_CIF / RKISP（按采集方案）, CONFIG_VIDEO_V4L2=y
   CONFIG_DMABUF_HEAPS=y, CONFIG_DMABUF_HEAPS_SYSTEM=y, CONFIG_DMABUF_HEAPS_CMA=y
   CONFIG_ROCKCHIP_MPP_SERVICE=y（vendor RKMPP 内核驱动）, CONFIG_RKNPU=y（vendor NPU 驱动）
   # 关闭自带 goodix 触摸驱动，避免与 gx_touch 抢 I2C 设备：
   # CONFIG_TOUCHSCREEN_GOODIX is not set
   # 若保留 pwm-backlight 节点，请按 dts 注释禁用，避免与 GP7101 背光混淆
   ```
3. Buildroot 内核 DTS 选择：`BR2_LINUX_KERNEL_DTS_SUPPORT=y`，`BR2_LINUX_KERNEL_INTREE_DTS_NAME` 指向板级 dts。
4. 若 `.ko` 未随镜像安装，可单独编译：
   ```bash
   make -C <sdk>/buildroot output/build/linux-custom M=<repo>/linux/drivers \
        ARCH=arm64 CROSS_COMPILE=$CROSS_COMPILE modules
   # 产物 linux/drivers/gp7101_bl.ko、gx_touch.ko
   ```

## 5. 烧录与启动链路

1. U-Boot（SPL + U-Boot proper/TPL，Rockchip `idbloader.img` + `u-boot.itb`）加载内核 Image 与 DTB；
2. 内核解析 DTB：注册 I2C → 匹配 `gp7101-backlight` / `edgecam,gx-touch`；注册 DSI panel → DRM；
   注册 V4L2 采集节点、RKMPP、RKNPU、dma-heap 设备节点；
3. 内核挂载 rootfs（Buildroot ext4）→ BusyBox init 依次执行 `/etc/init.d/S*`：
   `S20edgecam-modules` 加载模块（若未内建）→ `S99edgecam` 启动 `edgecam`；
4. `edgecam` 打开 `/dev/video0`、`/dev/dri/card0`、RKNN 模型、`/dev/input/eventX`，进入采集-处理-显示-推理循环。

## 6. Bring-up 顺序与验收命令

> 建议按顺序逐级打通，每步用独立命令确认后再进下一步；先 `export` 如下变量方便重复：
> `export LD_LIBRARY_PATH=/usr/lib:/usr/lib64`。

### 第 1 步：I2C 总线与设备探测
```bash
i2cdetect -y 4          # 实际总线号按硬件；应看到 0x58(GP7101) 与 0x5d 或 0x14(触摸)
dmesg | grep -i -E "i2c|gp7101|gx-touch"
```

### 第 2 步：背光（GP7101）
```bash
modprobe gp7101_bl
dmesg | grep -i gp7101
ls /sys/class/backlight/                 # 应出现 gp7101-backlight
cat /sys/class/backlight/gp7101-backlight/max_brightness   # 255
echo 128 > /sys/class/backlight/gp7101-backlight/brightness
echo 0   > /sys/class/backlight/gp7101-backlight/brightness  # 关闭
```
通过标准：写亮度后背光有明暗变化；`i2cget`/逻辑分析仪可见 `[0x03][pwm]` 2 字节写事务。

### 第 3 步：MIPI DSI 屏点亮（DRM）
```bash
ls /sys/class/drm/                        # 找到 card0-DSI-1
cat /sys/class/drm/card0-DSI-1/status     # connected
cat /sys/class/drm/card0-DSI-1/modes      # 800x480
dmesg | grep -i -E "drm|dsi|panel"
```
若黑屏先查 `panel-init-sequence`、时序、lane 数、供电/复位 GPIO；参见第 8 节排查表。
可临时用 `modetest -M rockchip -c`、`modetest -M rockchip -p` 确认 connector/crtc/plane 状态。

### 第 4 步：触摸（GX touch）
```bash
modprobe gx_touch
dmesg | grep -i -E "gx-touch|gt911"
grep -i -A6 "gx-touch" /proc/bus/input/devices   # 记下 eventX
evtest /dev/input/eventX                         # 触摸应打印 ABS_MT_POSITION_X/Y
```
通过标准：按下/滑动/抬起时 evtest 出现 `ABS_MT_TRACKING_ID`、坐标与 `SYN_REPORT`，且无 I2C 错误。

### 第 5 步：V4L2 采集
```bash
v4l2-ctl -d /dev/video0 --list-formats-ext
v4l2-ctl -d /dev/video0 --set-fmt-video=width=1280,height=720,pixelformat=HEVC \
         --stream-mmap --stream-count=60 --stream-to=/tmp/cap.hevc
ls -l /tmp/cap.hevc                      # 非 0，约每秒若干帧码流
```
通过标准：能连续 dqbuf 无超时、文件非空；`ffprobe`/PC 端可解码验证码流完整。

### 第 6 步：MPP 硬解 + RGA + DRM 显示（先关 NPU）
```bash
edgecam --mode hw --source stream --camera-dev /dev/video0 --display-dev /dev/dri/card0 \
        --disp-w 800 --disp-h 480 --rotation 0 --no-npu --no-touch --frames 300 --bench
```
通过标准：屏幕实时显示摄像头画面、无花屏/撕裂；日志 2 秒一条 `[stat] inst_fps≈30`；
`cat /sys/kernel/debug/rkrga/load` 可见 RGA 占用上升。

### 第 7 步：RKNN 单核/多核推理（先关显示）
```bash
edgecam --mode hw --no-display --no-touch --frames 60 --bench
```
再单独验证每个核：`--npu-cores 1` / `2` / `3`，比较每核处理帧数与总吞吐。
通过标准：日志出现 `[infer] seq=.. core=0..2 dets=..`，三核都有任务；无 `rknn_* failed`。

### 第 8 步：整机联调（显示 + 三核 NPU + 触摸 + OSD）
```bash
edgecam --mode hw --source stream --camera-dev /dev/video0 --display-dev /dev/dri/card0 \
        --touch-dev /dev/input/event2 --model /usr/share/edgecam/yolov5s_rk3588.rknn \
        --labels /usr/share/edgecam/coco_80.txt --npu-cores 3 --disp-w 800 --disp-h 480 \
        --conf 0.25 --iou 0.45 --bench
# 或作为服务：
/etc/init.d/S20edgecam-modules start
/etc/init.d/S99edgecam start
tail -f /var/log/edgecam.log
```

调优（可选，写入启动脚本）：
```bash
for p in /sys/devices/system/cpu/cpufreq/policy*/scaling_governor; do echo performance > $p; done
ls /sys/class/devfreq/            # 找到 NPU/devfreq 节点后设置为 performance
```

## 7. 触摸标定（与启动联调）

见 `docs/05-model-and-calibration.md` 第 2 节与 `scripts/calibrate_touch.sh`。标定生成 `/etc/pointercal` 后
重启 edgecam，OSD 触摸十字应与手指位置一致（标定模式下逐点核对 5 个角点）。

## 8. 常见问题排查

| 现象 | 优先检查 |
|---|---|
| `i2cdetect` 看不到 0x58 | I2C 总线号是否写错、pinctrl、上拉、设备供电、GP7101 地址是否为 0x58（数据手册 0xB0 右移 1 位） |
| 背光模块 probe 失败 / `-ENODEV` | dts 节点 `status`、`compatible = "gp7101-backlight"`、`reg = <0x58>` 是否正确；I2C 总线是否 `status = "okay"`；`dmesg` 中 i2c 错误 |
| 写亮度无变化 | 是否被 pwm-backlight 节点抢占了背光控制；`ls /sys/class/backlight/` 是否两个设备；示波器/逻辑分析仪抓 0x58 写事务 |
| 背光能亮但屏黑/花屏 | panel init sequence、时序 porch/clock、lane 数、DSI 路由、panel `backlight`/复位 GPIO 极性；先 `dmesg | grep drm` |
| 触摸 probe 失败 `-EREMOTEIO` | I2C 地址不匹配：`reg` 与复位时 INT 电平决定的地址（0x5D/0x14）不一致；先试 `echo` 修改 dts `reg` 重编 dtb；确认 reset 时序上电顺序 |
| 触摸无中断 | `interrupts` 属性/触发类型与硬件一致；`irq-gpios` 复位后是否切回 input；INT 是否被其他驱动占用 |
| 触摸坐标错位/方向反 | 运行 `ts_calibrate` 生成 `/etc/pointercal`；检查 `touchscreen-swapped-x-y` / `inverted-x/y`；旋转屏幕时不要同时旋转触摸 |
| V4L2 `VIDIOC_S_FMT` 失败/格式回退 | 节点是否支持 `V4L2_CAP_VIDEO_CAPTURE`（单平面）；fourcc 与节点输出（HEVC/H264）是否一致；多平面节点需改用 MPLANE API |
| MPP 解码超时/无输出 | 码流缺 SPS/PPS；`--codec` 与码流不符；V4L2 每包不是完整帧（需在采集侧按 access unit 切包） |
| RGA 报错 | 宽高未按 16 对齐（RGB 输出）；dma-buf 非连续或大小不足；`wstride/hstride` 单位（像素 vs 字节）是否错误 |
| DRM `drmModePageFlip` 失败 | 是否有 Weston/显示服务占用 DRM master；先停掉显示服务；检查 `drmSetMaster` 日志 |
| RKNN init 失败 | `librknnrt.so` 版本过旧（<1.5.0）或模型不是 rk3588 目标；`LD_LIBRARY_PATH` 是否包含 runtime |
| RKNN 检测框全空/乱框 | 模型输出不是 raw logits 契约（见 docs/01 §5）；`--conf` 过高；输入未 RGB/未归一化；`mean/std` 配置与预处理不一致 |
| 画面撕裂/偶发花屏 | 显示缓冲被提前复用（确认 `DrmDisplay` 持有 `current_`）；dma-heap 使用 uncached；RGA 写与 flip 同步（`IM_SYNC`） |
| 帧率低 | CPU/NPU governor 非 performance；NPU 输入不是零拷贝（误用 `rknn_inputs_set`）；显示 `present` 每帧等待 vblank 阻塞主循环（可改双缓冲异步 flip） |
| 进程退出时 DRM 报错 | 正常：close 时先关闭 CRTC 再 `RmFB`/`DropMaster`；可忽略 `drmDropMaster` 的权限提示 |
