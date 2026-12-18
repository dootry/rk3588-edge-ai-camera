# 05 · 模型转换与触摸标定

本文档只涉及两件"和硬件/算法交付物强相关"的离线工作：

1. 把训练好的 YOLOv5 `.pt` 转成 RK3588 可用的 `.rknn`（保持与 `app/src/yolo_postprocess.cpp` 的 raw-logits 契约）；
2. 在板端用 tslib 完成触摸 5 点标定，生成 `/etc/pointercal` 供 `TouchInput` 做坐标映射。

两者都不依赖 `edgecam` 进程本身，可以先离线准备好，再部署到 `/usr/share/edgecam/` 与 `/etc/`。

---

## 1. YOLOv5 → RKNN 转换

### 1.1 为什么是"raw logits"契约

RKNN 官方 YOLOv5 demo 常见做法是把后处理（sigmoid、网格解码、NMS）放进模型或依赖 `rknn_set_custom_string`，
而本项目把**全部解码逻辑放在 CPU 侧**（`app/src/yolo_postprocess.cpp`），模型只导出 neck 之后三个卷积分支的**原始输出**。
这样做的原因：

- 后处理即 C++ 单元测试覆盖的对象（`make test` 可在主机直接验证），不依赖 RKNN runtime 版本行为；
- 可按 `--conf/--iou` 运行时调阈值，无需重转模型；
- 输出张量格式固定，`RknnCore` 只做 `rknn_query` 打印维度，不做任何解析假设（按 H/W 反推 stride，输出顺序无关）。

契约内容（`docs/01-architecture.md` §5 有同款说明）：

| 项 | 约定 |
|---|---|
| 输入 | `1×3×640×640`，`uint8`，**RGB** 顺序，值域 `0..255` |
| 归一化 | 在 RKNN 内完成：`mean=[0,0,0]`、`std=[255,255,255]` → 等价 `x/255` 到 `0..1`，与 YOLOv5 训练一致 |
| 输出 | 3 个 NCHW `float32` 张量：`[1,255,80,80]`（stride 8）、`[1,255,40,40]`（stride 16）、`[1,255,20,20]`（stride 32） |
| 通道布局 | 通道 = anchor(3) × 85；每个 anchor 的 85 维 = `[tx, ty, tw, th, obj, cls0..cls79]` |
| 数值含义 | 全为 sigmoid 之前的 raw logits，**不含** grid offset / anchor 缩放 / sigmoid |
| 解码（CPU） | `cx=(sigmoid(tx)*2-0.5+gx)*stride`，`cy=(sigmoid(ty)*2-0.5+gy)*stride`，`w=(sigmoid(tw)*2)^2*anchor_w`，`h` 同理，`conf=sigmoid(obj)*sigmoid(cls_k)` |

> 输入是 RGB 而非 BGR：`Pipeline::preprocess_npu` 用 RGA 把 NV12 转成 `RK_FORMAT_RGB_888`，不交换通道。
> 若自行修改了转换脚本的 `mean/std`（例如写成 BGR 均值），需同步修改预处理侧的 `to_rga_format` 目标格式，二者必须一致。

### 1.2 转换环境

在 **x86_64 Linux**（或 Docker 容器）上执行，RKNN-Toolkit2 不支持 Windows / macOS：

```bash
python3 -m venv ~/rknn && source ~/rknn/bin/activate
pip install "rknn-toolkit2==1.6.0"      # 需 x86_64 + Python 3.8~3.10；也可用 Rockchip 提供的 whl
pip install torch torchvision onnx      # 仅用于加载 .pt 与导出 ONNX

git clone --depth 1 https://github.com/ultralytics/yolov5
pip install -r yolov5/requirements.txt
```

版本说明：

- `rknn-toolkit2` 需提供 `rk3588` 目标；1.6.0 为脚本默认验证版本，1.5.x/1.6+ 的 `RKNN()` API（`config/build/export_rknn`）一致；
- Ultralytics YOLOv5（非 YOLOv8）的 `models.experimental.attempt_load` 是脚本入口。若 `yolov5` 目录内 `attempt_load` 签名变化，只需保证能返回 `.float().eval()` 的 `DetectionModel`；
- 生成的 `.rknn` 需要板端 `librknnrt.so` 版本 ≥ 转换工具版本（至少 1.5.0），见排错表。

### 1.3 转换命令

**推荐先转 FP16（`--quantize none`）验证精度与链路**：

```bash
python3 model/export_rknn.py \
    --weights yolov5s.pt \
    --yolov5-dir ./yolov5 \
    --output model/yolov5s_rk3588.rknn \
    --target rk3588 \
    --imgsz 640 \
    --quantize none
```

**INT8 量化**（需校准集，建议 ≥ 100 张实际场景图，覆盖白天/夜间/逆光/不同距离）：

```bash
# calib.txt：每行一张图片的绝对/相对路径
find /data/calib -name '*.jpg' > calib.txt

python3 model/export_rknn.py \
    --weights yolov5s.pt \
    --yolov5-dir ./yolov5 \
    --output model/yolov5s_rk3588_int8.rknn \
    --target rk3588 \
    --quantize int8 \
    --dataset calib.txt
```

其他参数：`--keep-onnx` 保留中间 ONNX 便于 Netron 查看；`--target rk3588s` 用于 RK3588S（仅核数/外设差异，NPU 同为三核）。

脚本内部流程（`model/export_rknn.py`）：

1. `attempt_load(weights, map_location="cpu")` → `.float().eval()`，冻结参数；
2. 把最后一层 `Detect` 替换为 `RawDetect`：前向仅返回 `tuple(self.m[i](x[i]) for i in range(self.nl))`，即三个 `[1, 3*(5+nc), H, W]` 的原始卷积输出（去掉 sigmoid / grid / anchor 解码）；
3. `torch.onnx.export(..., opset_version=12, input_names=["images"], output_names=["p3","p4","p5"])`，虚拟输入 `1×3×640×640`；
4. `rknn.config(mean_values=[[0,0,0]], std_values=[[255,255,255]], target_platform="rk3588", optimization_level=3)`；
5. `rknn.load_onnx` → `rknn.build(do_quantization=(quantize=="int8"), dataset=...)` → `rknn.export_rknn`；
6. 非 `--keep-onnx` 时删除中间 `.onnx`。

### 1.4 转换后检查

1. **ONNX 侧**（可选，`--keep-onnx` 后）：Netron 打开应看到 3 个输出，形状 `[1,255,80,80]` / `[1,255,40,40]` / `[1,255,20,20]`（batch 维可能是 `1`）。若看到 `[1,6300,85]` 之类，说明替换未生效——仍是原 `Detect` 层。
2. **RKNN 侧**：可写 5 行 Python 打印 `rknn_query(RKNN_QUERY_INPUT_ATTR/OUTPUT_ATTR)`；或直接看板端首次加载时 `RknnCore::init` 打印的：
   ```
   [rknn] core0 input=640x640x3 type=.. fmt=.. | out[0] dims=1x255x80x80
   [rknn] core1 ... out[1] dims=1x255x40x40
   ...
   ```
   三个输出维度只要**集合**是 `{80×80, 40×40, 20×20}` 即可，通道 `255`；输出顺序无关（后处理按 H/W 识别 stride）。
3. **精度侧**：FP16 与 PyTorch 原模型在同一张图上对比 dets 数量与框位置（sim 模式用的是合成目标，不能作为精度依据）；INT8 若掉点明显，优先扩校准集而非降低阈值。

### 1.5 自定义数据集模型

- **类别名**：`--labels /path/to/labels.txt`（每行一个类别名、行号即 class id）。默认 `model/labels/coco_80.txt` 是 80 类 COCO，行数必须 ≥ 模型 `nc`。
- **类别数 ≠ 80**：`cls_num` 目前在 `app/include/edgecam/config.h` 中默认为 80（**无 CLI 选项**）。需要改两处：
  1. `Config::cls_num` 改为你的 `nc`（或自行加 `--cls-num` 解析）；
  2. `app/src/yolo_postprocess.cpp` 的 `kYoloAnchors` 若训练时用了自定义 anchors（YOLOv5 默认 `--anchor` 由 `--img-size` 自动计算，640 时等于内置 COCO anchors），按 `detect layer` 的 anchor 顺序 `[int(round(x))]` 替换。
- **输入尺寸 ≠ 640**：`--imgsz 512/768` 转换，运行时加 `--model-w 512 --model-h 512`（必须为 32 的倍数，且宽高相同）。`NpuScheduler` 按 `cfg.model_w/h` 分配 NPU 输入 dma-buf，`Pipeline::preprocess_npu` 的 letterbox 填充与后处理也都使用这一尺寸；`RknnCore` 会校验 `in_attr.size == model_w*model_h*3`，不一致时打印注意日志。后处理按 `stride = model_w / W`（须为 8/16/32）识别三个分支，因此标准 YOLOv5 的多尺度输出可直接兼容 320/512/640/768 等尺寸。

### 1.6 模型与标签部署

Buildroot 打包时 `edge-ai-camera` 包会自动安装（见 `buildroot/package/edge-ai-camera/edge-ai-camera.mk`）：

| 源文件（仓库内） | 目标路径（板端） | 何时安装 |
|---|---|---|
| `model/labels/coco_80.txt` | `/usr/share/edgecam/coco_80.txt` | 总是 |
| `model/yolov5s_rk3588.rknn` | `/usr/share/edgecam/yolov5s_rk3588.rknn` | 打包时该文件存在才安装，否则构建日志与 `post-build.sh` 打 `WARN` |
| `model/yolov5s_rk3588_int8.rknn` 等其它文件名 | 不自动安装 | 手动 `scp` 后用 `--model` 指定 |

运行期也可用 `--model` / `--labels` 指向任意路径，无需重新打包。

---

## 2. 触摸标定

### 2.1 坐标链路

```
GX 触摸芯片 ──I2C──▶ gx_touch.c ──input event──▶ TouchInput (edgecam) ──▶ OSD 十字 / 显示坐标(px)
  raw x,y (0..面板原始范围)        ABS_MT_*       pointercal 线性变换        0..disp_w-1 / 0..disp_h-1
```

各层职责要分清，**方向/翻转问题尽量在驱动层解决，标定只解决"线性比例/偏移"**：

| 层 | 负责 | 配置位置 |
|---|---|---|
| 驱动 `gx_touch.c` | 按屏幕安装方向交换/翻转原始坐标；上报 `ABS_MT_SLOT/TRACKING_ID/POSITION_X/Y` | 设备树 `touchscreen-swapped-x-y`、`inverted-x`、`inverted-y`、`touchscreen-size-x/y` |
| 驱动 | 决定芯片 I2C 地址（复位时 INT 电平） | 设备树 `reg = <0x5d>` 或 `<0x14>`，`irq-gpios`、`reset-gpios`；详见 `docs/03-drivers-and-dts.md` §2 |
| 标定 `ts_calibrate` | 生成 `/etc/pointercal`（raw → 屏幕坐标的 3×2 仿射 + 缩放因子） | `scripts/calibrate_touch.sh` |
| 应用 `TouchInput` | 读 `/etc/pointercal`；把 input 事件坐标映射到显示坐标并 clamp；无文件时退化用原始坐标 | `--touch-dev`、`--pointercal` |
| OSD `overlay.cpp` | 在显示 dma-buf 上画白色十字（若显示经 RGA 旋转，应用把触摸坐标按**屏幕方向**对应到显示坐标） | 无（运行时自动） |

`TouchInput` 的映射公式（`app/src/hw/touch_input.cpp`）：

```
x' = (a*x + b*y + c) / s
y' = (d*x + e*y + f) / s
```

`x,y` 为 input 子系统上报的坐标，`x',y'` 为显示像素坐标；结果 clamp 到 `[0, disp_w-1] / [0, disp_h-1]`。
若 `/etc/pointercal` 不存在或格式不是 7 个整数，启动日志打印 `[touch] 未读取到有效的 /etc/pointercal，使用原始坐标（可先运行 ts_calibrate）`，
此时仅当驱动上报的坐标已等于屏幕坐标时可用。

### 2.2 前提检查（板端）

```bash
# 1) 模块加载
lsmod | grep -E 'gx_touch|gp7101'
dmesg | grep -iE 'gx-touch|gx_touch|touch'

# 2) 确认 input 节点（event 号可能不是 2）
cat /proc/bus/input/devices | grep -A6 -iE 'touch|gx'
#   看 "Handlers=mouse0 event2" 里的 eventN，实际值传给 --touch-dev / TSLIB_TSDEVICE

# 3) 确认触摸中断在计数（手指按下时增加）
grep -iE 'gx|touch' /proc/interrupts

# 4) 原始坐标冒烟（可选；有 hexdump 时）
hexdump -x /dev/input/event2 | head        # 按下/移动/抬起应有 EV_ABS / EV_SYN 记录
```

tslib 的 `ts_calibrate` 需要用 input event 设备，需在 Buildroot 中启用 `BR2_PACKAGE_TSLIB=y`（本仓库的 `edgecam` defconfig 已默认选中）。
板端若没有 `ts_calibrate`，检查 rootfs 里 `/usr/bin/ts_calibrate` 是否存在；脚本会给出提示。

### 2.3 标定步骤

1. **停掉正在运行的 edgecam**（可选但推荐，避免 OSD 十字干扰按压点判断；标定本身走 tslib 直接读 event 设备，不冲突）：
   ```bash
   /etc/init.d/S99edgecam stop
   ```
2. **以 root 执行标定脚本**（部署 `scripts/calibrate_touch.sh` 到板端，如 `/usr/bin/calibrate_touch.sh`）：
   ```bash
   TSLIB_TSDEVICE=/dev/input/event2 sh /usr/bin/calibrate_touch.sh
   ```
   脚本行为：校验设备节点存在 → 校验 `ts_calibrate` 存在 → 若无 `/etc/ts.conf` 则写入标准 5 模块配置（`input / pthres / variance / dejitter / linear`）→ 调用 `ts_calibrate`（自动识别屏幕分辨率，5 个十字依次点击）。
3. **按提示点击 5 个十字中心**：左上 → 右上 → 右下 → 左下 → 中间。用触控笔或细指尖，点在十字中心 ±1mm 内；点完等待回到 shell，脚本会打印 `/etc/pointercal` 内容。
4. **确认生成**：
   ```bash
   cat /etc/pointercal      # 应为 7 个整数，如 "-12340 120 3250000 95 -23100 1870000 65536"
   ```
5. **重启应用验证**：
   ```bash
   /etc/init.d/S99edgecam start
   # 或手动前台启动（sim 无法验证触摸；hw 下）：
   edgecam --mode hw --touch-dev /dev/input/event2 --pointercal /etc/pointercal --bench
   ```
   手指在屏幕四角与中心点击，OSD 白色十字应落在指尖下方；日志不应再出现"未读取到有效的 /etc/pointercal"警告。

标定完成后可把 `/etc/pointercal` 拷贝备份；重新烧录 rootfs 会丢失，需要重新标定（或把标定结果放进 overlay，但每块屏个体差异建议逐台标定）。

### 2.4 `pointercal` 格式与手工核对

- 7 个 32 位十进制整数：`a b c d e f s`；
- 单位：`a/b/d/e` 无量纲，`c/f` 与 `s` 同量纲（tslib 生成的 `s` 通常为 65536）；
- 恒等变换写作 `1 0 0 0 1 0 1`（若驱动坐标已等比例映射到屏幕）；
- 旋转屏幕（面板安装方向变了）时：**先改设备树的 `swapped-x-y` / `inverted-x/y` 并重新标定**；不要指望 `pointercal` 单独纠正 90°（它只是仿射，旋转 90° 的交换/翻转会导致十字随位置漂移与轴反向同时出现）。
- 若显示侧用了 `--rotation 90/180/270`（RGA 显示旋转），触摸 input 坐标系统仍是面板原始方向；`overlay.cpp` 中的 `detection_to_display` 只负责把检测框换算到旋转后的显示坐标，**触摸映射仍需与物理面板方向一致**：请在测试时确认十字与手指一致；不一致时调整设备树 `inverted-x/y`/`swapped-x-y` 或重新以面板方向标定。

### 2.5 常见问题

| 现象 | 排查与处理 |
|---|---|
| `ts_calibrate: command not found` | Buildroot 未启用 tslib；重新配置 `BR2_PACKAGE_TSLIB=y` 并重编 rootfs |
| 脚本报错"触摸设备不存在" | `eventN` 号不对：`cat /proc/bus/input/devices` 找 `gx` 设备并改 `TSLIB_TSDEVICE` / `--touch-dev` |
| 点击无反应、`ts_calibrate` 一直等 | 看 `grep gx /proc/interrupts` 是否增长；检查 `interrupts`/`irq-gpios`/`reset-gpios` 电平与极性（`docs/03` §2）；读芯片 PID 是否 0x00（地址或供电问题） |
| 能点但坐标完全乱跳 | 驱动上报点数据错位：确认 0x814E bit7=1 且低 4 位为点数，0x814F 按 8 字节/点解析；先看 `hexdump` 的 ABS 值是否连续 |
| 十字偏移/比例不对 | 重新运行 `ts_calibrate`；确认标定时点击了十字中心；确认 `--disp-w/h` 与面板实际分辨率一致（`pointercal` 是在 tslib 识别的分辨率下生成的） |
| X/Y 轴对调或上下/左右反 | 改 dts：`touchscreen-swapped-x-y;`、`inverted-x;`、`inverted-y;`，重编 dtb 后**重新标定** |
| 多点触控只上报一个点 | `input_mt_init_slots(5, INPUT_MT_DIRECT)` 与 `input_mt_slot` 是否成对；驱动按 slot id 上报，应用侧只画主点；先确认单点可用 |
| 标定文件被覆盖/丢失 | `/etc` 在 rootfs 可写分区上，重新烧写后重标；或把该机型 `pointercal` 加到 rootfs overlay 作为默认值 |
| edgecam 日志提示使用原始坐标 | `/etc/pointercal` 不存在或不是 7 个整数；运行 `calibrate_touch.sh` 后重启应用 |

驱动层细节（寄存器、复位时序、地址选择）见 `docs/03-drivers-and-dts.md` §2；标定命令与检查见 `docs/02-build-and-bringup.md` §7。

---

## 3. 交付检查清单

| 检查项 | 命令 / 位置 | 通过标准 |
|---|---|---|
| 模型已转换且为 raw 输出 | 板端启动日志 `[rknn] coreN ... out[i] dims=1x255xHxW` | 三个输出 H×W ∈ {80×80, 40×40, 20×20} |
| 标签与 `--labels` 匹配 | `wc -l /usr/share/edgecam/coco_80.txt` | ≥ 模型类别数（默认 80） |
| 模型精度可用 | hw 模式对着实际场景，`[infer]` 日志有合理 `dets` 与类别名 | 主要目标被检出，框贴合 |
| 触摸标定已生成 | `cat /etc/pointercal` | 7 个整数，非空 |
| 触摸与显示对齐 | 四角+中心点按 | OSD 十字与指尖重合，无"使用原始坐标"警告 |
| 标定脚本部署 | `ls -l /usr/bin/calibrate_touch.sh`（或任意路径） | 可执行，内容与 `scripts/calibrate_touch.sh` 一致 |
