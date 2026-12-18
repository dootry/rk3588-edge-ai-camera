# 03 · 驱动与设备树说明

本项目的两个板级外设驱动均为 **out-of-tree 内核模块**（`linux/drivers/`），不修改内核源码树，
由 Buildroot 包 `edgecam-drivers` 编译安装，也可手动 `make -C <kernel> M=<dir> modules`。
驱动同时兼容内核 5.10 / 6.1（两参数 `probe`）与 6.3+（单参数 `probe`，见 `LINUX_VERSION_CODE` 分支）。

```
linux/drivers/
├── Makefile        # obj-m += gp7101_bl.o gx_touch.o
├── gp7101_bl.c     # I2C PWM 背光
└── gx_touch.c      # GT911 兼容电容触摸（input MT protocol B）
```

---

## 1. GP7101 背光驱动（`gp7101_bl.c`）

### 1.1 硬件要点
- GP7101 是 I2C 转 PWM 的背光控制芯片，输出 PWM 驱动背光升压/恒流电路（如 SY7201）。
- I2C 7 位地址 **0x58**（数据手册写 0xB0 是含读写位的 8 位地址，右移 1 位即 0x58）。
- 关键寄存器：
  | 寄存器 | 含义 |
  |---|---|
  | `0x03` | 8 位 PWM 占空比，写 1 字节，0x00（灭）~0xFF（最亮）。本驱动使用该模式 |
  | `0x02` | 16 位 PWM 模式（占空比高/低字节），本项目未用 |
- 一次亮度更新 = 单条 I2C 写消息 `[0x03][pwm]`（共 2 字节），与 `i2c_transfer` 的 `msg.flags = 0`。

### 1.2 驱动实现
- 使用标准 `backlight` 子系统：`devm_backlight_device_register()` + `backlight_ops.update_status`。
- 注册设备名 `gp7101-backlight`（`/sys/class/backlight/gp7101-backlight/`）。
- `update_status` 逻辑：
  1. 若 `power != FB_BLANK_UNBLANK`、`fb_blank != FB_BLANK_UNBLANK` 或状态位带 `BL_CORE_SUSPENDED/BL_CORE_FBBLANK`，亮度强制 0；
  2. 把 `0..max_brightness` 线性映射到 `0..255` 的 8 位 PWM：`pwm = brightness * 255 / max_brightness`；
  3. 写寄存器 0x03。
- probe 读取设备树：`max-brightness-levels`（兼容 `max-brightness`）与 `default-brightness-level`，
  范围校验后注册背光设备并立即 `backlight_update_status()` 点亮屏幕。
- `options = BL_CORE_SUSPENDRESUME`，系统挂起/恢复时会重新下发当前亮度。

### 1.3 设备树节点与属性
```dts
&i2c4 {
    status = "okay";
    clock-frequency = <400000>;

    gp7101_backlight: backlight@58 {
        compatible = "gp7101-backlight";
        reg = <0x58>;
        max-brightness-levels = <255>;      /* 支持 1..255，默认 255 */
        default-brightness-level = <128>;   /* 上电默认亮度，超过 max 会被截断 */
    };
};
```
面板节点中通过 `backlight = <&gp7101_backlight>;` 关联（`simple-panel-dsi` 等面板驱动会在
enable/disable 时调用 `backlight_enable/disable`，用户也可通过 sysfs 调亮度）。

> 若板级 dts 自带 `pwm-backlight`（通常标签 `&backlight`），请将其 `status = "disabled"`，
> 避免系统出现两个背光设备造成调光对象混淆；若两者同时存在，`/sys/class/backlight/` 会出现
> `gp7101-backlight` 与 `backlight` 两个目录。

### 1.4 验证命令
```bash
i2cdetect -y 4                                    # 0x58 出现
i2cget -y 4 0x58 0x03                             # 可选：读当前 PWM（部分批次支持读回）
ls /sys/class/backlight/gp7101-backlight/
cat /sys/class/backlight/gp7101-backlight/max_brightness   # 255
echo 200 > /sys/class/backlight/gp7101-backlight/brightness
echo 10  > /sys/class/backlight/gp7101-backlight/brightness
dmesg | grep -i gp7101
```
通过标准：背光亮度随写入值线性变化；写 0 全灭；`dmesg` 出现 `GP7101 backlight @0x58: max=255 default=128`。

---

## 2. GX Touch 触摸驱动（`gx_touch.c`）

### 2.1 芯片协议（GT911 兼容）
- I2C 7 位地址 0x5D 或 0x14；使用 **16 位寄存器地址（高字节先发）**。
- 寄存器地图（关键部分）：

  | 地址 | 长度 | 说明 |
  |---|---|---|
  | `0x8140` | 4 | Product ID（ASCII，GT911 为 `"911\0"`） |
  | `0x814E` | 1 | 状态：bit7=1 表示坐标就绪，bit3..0=触摸点数（0~5） |
  | `0x814F` | 8×N | 触摸点数据，每点 8 字节：`track_id, x_lo, x_hi, y_lo, y_hi, w_lo, w_hi, reserved` |
  | `0x8047`~`0x8100` | 186 | 配置区（分辨率上限、触发方式、扫描周期等；默认由模组固件决定，本项目不改写） |

- 坐标读取流程：读 `0x814E` → 若 bit7 为 1 且点数 N>0，读 `0x814F` 起 N×8 字节 →
  上报 input → 向 `0x814E` 写 `0x00` 清状态。
- **I2C 地址选择**：GT911 在复位释放瞬间采样 INT 引脚电平决定地址（INT 低→0x5D，高→0x14，
  以数据手册为准）。驱动在 `reset-gpios` 有效时：拉低 reset → 按 `client->addr == 0x14` 设置 INT 电平 →
  释放 reset（等待 60ms）→ 将 `irq-gpios` 切回输入。若硬件用上下拉电阻固定地址，可省略 `irq-gpios`。

### 2.2 驱动实现
- `probe`：获取可选 `reset-gpios`/`irq-gpios` → 复位时序 → 读 `0x8140` Product ID（失败返回错误码，
  非 `9` 开头打印告警但继续）→ 读取 `touchscreen-size-x/y` 与方向属性 → 分配 input 设备 →
  `input_mt_init_slots(5, INPUT_MT_DIRECT)` → `devm_request_threaded_irq(IRQF_ONESHOT)` →
  `input_register_device()`（并注册 devm 清理动作）。
- 中断线程 `gx_irq_handler`：
  - 读状态寄存器；未就绪直接返回；
  - 读取 N 个点，按 `swap_xy`/`invert_x`/`invert_y` 变换并 clamp 到 `[0,max]`；
  - 对 slot 0..4 依次 `input_mt_slot` + `input_mt_report_slot_state(active)`；活动点上报
    `ABS_MT_POSITION_X/Y`、`ABS_MT_TOUCH_MAJOR=8`；
  - `input_mt_sync_frame()` + `input_sync()`；清状态寄存器 0x814E。
- 输入设备名 `gx-touch`，`/dev/input/eventX` 由内核动态分配；`edgecam` 通过 `--touch-dev` 指定，
  或用 `/proc/bus/input/devices` 的 `Handlers=eventX` 查得。

### 2.3 设备树节点与属性
```dts
&i2c4 {
    gx_touch: touch@5d {
        compatible = "edgecam,gx-touch";
        reg = <0x5d>;                                  /* 或 <0x14> */
        interrupt-parent = <&gpio0>;
        interrupts = <RK_PB0 IRQ_TYPE_LEVEL_LOW>;      /* INT 引脚，触发类型与硬件一致 */
        irq-gpios = <&gpio0 RK_PB0 GPIO_ACTIVE_HIGH>;  /* 可选：复位时驱动 INT 选地址 */
        reset-gpios = <&gpio0 RK_PB1 GPIO_ACTIVE_LOW>; /* 低有效复位 */
        touchscreen-size-x = <800>;
        touchscreen-size-y = <480>;
        /* touchscreen-swapped-x-y; */
        /* touchscreen-inverted-x; */
        /* touchscreen-inverted-y; */
    };
};
```

| 属性 | 必需 | 说明 |
|---|---|---|
| `compatible` | 是 | `"edgecam,gx-touch"`（注意不是 goodix 的 compatible） |
| `reg` | 是 | 0x5d 或 0x14，与复位时 INT 电平匹配 |
| `interrupts` | 是 | 触摸 INT 对应的 GPIO 中断，触发类型按硬件设计（常为低电平或下降沿） |
| `reset-gpios` / `irq-gpios` | 否 | 有则驱动执行上电复位与地址选择；无则依赖外部 RC/上拉与固定地址 |
| `touchscreen-size-x/y` | 是 | 触摸原始坐标最大值（一般等于屏幕分辨率） |
| `touchscreen-swapped-x-y` 等 | 否 | 屏幕方向调整（仅影响触摸数据，不影响显示旋转） |

> 与内核自带 `goodix` 驱动冲突：确认 `CONFIG_TOUCHSCREEN_GOODIX` 关闭，或该板 dts 不存在
> `compatible = "goodix,gt911"` 的节点，否则同一 I2C 设备会被先匹配的驱动占用。

### 2.4 验证命令
```bash
modprobe gx_touch
dmesg | grep -i -E "gx-touch|gx_touch"
grep -i -B2 -A6 "gx-touch" /proc/bus/input/devices
evtest /dev/input/eventX        # 按下/移动/抬起
# 触发一次 i2c 读，确认链路正常
i2ctransfer -y 4 w2@0x5d 0x81 0x40 r4
```
通过标准：`gx-touch ready @0x5d: 800x480, irq=...`；evtest 坐标随触点连续变化，
抬起后所有 slot 释放（`ABS_MT_TRACKING_ID = -1`）。

### 2.5 调试小贴士
- 读 ID 失败（`-EREMOTEIO`/`-ENXIO`）：先确认 `reg` 与 INT 复位电平匹配（0x5D vs 0x14）；
  再查 I2C 上拉与总线速率（400k 下走线长可降到 100k）。
- 触摸跳点/抖动：可在配置区 `0x8047` 起的 `module_switch1/2` 调整触发方式与消抖（需按模组厂
  配置表写入，本驱动保持默认）；或在应用层读取 `ABS_MT` 事件时做简单滤波。
- 多点顺序：GT911 的 track id 为点索引 0..4，本驱动按 slot=索引上报，单指/双指场景均稳定；
  若需要跨帧追踪同一手指，可按 track id 动态分配 slot。

---

## 3. 设备树集成（`linux/dts/rk3588-edge-ai-camera.dtsi`）

文件包含三个部分：`&i2c4` 下的背光与触摸节点、`&dsi` 下的 `panel@0` 骨架、
以及背光/触摸/面板占位说明。**合并前必须按原理图核对以下占位项**：

| 占位项 | 文件中的值 | 如何确认 |
|---|---|---|
| 外设 I2C 总线 | `&i2c4` | 原理图 I2C 控制器编号；若不同整体替换 |
| I2C pinctrl | 未写（假设板级 dts 已配） | 看板级 dts 是否已有 `&i2c4 { pinctrl-0=...; }`；没有则补 `i2c4m2_xfer` 等实际组 |
| 背光地址/属性 | `0x58`、255、128 | 原理图/需求 |
| 触摸地址 | `0x5d` | 硬件 INT 电平决定 0x5D 或 0x14 |
| 触摸 INT/RST | `gpio0 RK_PB0 / RK_PB1` | 原理图 GPIO 编号与有效电平 |
| 触摸坐标范围 | 800×480 | 屏幕分辨率；若与 `--disp-w/h` 不同需同步修改 |
| DSI 标签 | `&dsi` | vendor `rk3588s.dtsi` 中的实际 label（可能是 `&dsi` 或 `&dsi0`） |
| 屏复位/使能 GPIO | `gpio1 RK_PB0 / RK_PB1` | 原理图与有效电平 |
| 屏供电 regulator | 注释掉 | 若板级有 LCD regulator，取消注释换成实际标签 |
| 时序参数 | 800×480@60 参考值 | 屏规格书（clock-frequency、porch、sync、polarity） |
| 初始化序列 | 注释留空 | 屏幕模组厂提供，填入 `panel-init-sequence` / `panel-exit-sequence` |
| 显示路由 | 未包含 | 沿用 SDK 参考板的 DSI PHY / VOP / `&dsi` 路由配置，仅把 `backlight` 指向 `<&gp7101_backlight>` |

集成步骤：
```bash
cp linux/dts/rk3588-edge-ai-camera.dtsi <kernel>/arch/arm64/boot/dts/rockchip/
# 在板级 dts 末尾添加：
#   #include "rk3588-edge-ai-camera.dtsi"
# 重新编译 dtb（Buildroot 全量 make 或 make linux-rebuild），烧录后检查：
ls /proc/device-tree/i2c*/backlight@58/        # 存在于实际总线节点下
cat /proc/device-tree/model
```

---

## 4. 模块编译、加载与依赖

```bash
# 在 SDK 里（已编译过内核，存在 Module.symvers 与 scripts/）
make -C <sdk>/buildroot/output/build/linux-custom ARCH=arm64 \
     CROSS_COMPILE=aarch64-buildroot-linux-gnu- M=<repo>/linux/drivers modules
# 得到 gp7101_bl.ko、gx_touch.ko；复制到板端 /lib/modules/$(uname -r)/extra/
# 板端：
depmod -a
insmod /lib/modules/$(uname -r)/extra/gp7101_bl.ko
insmod /lib/modules/$(uname -r)/extra/gx_touch.ko
lsmod | grep -E "gp7101|gx_touch"
```
- Buildroot 包 `edgecam-drivers` 已自动完成编译与安装（`/lib/modules/<ver>/extra/`），
  `S20edgecam-modules` 负责启动时 `modprobe`。
- 若内核启用了模块签名强制（`CONFIG_MODULE_SIG_FORCE`），需用 SDK 的签名机制签名模块，
  或在调试阶段关闭模块签名校验。
