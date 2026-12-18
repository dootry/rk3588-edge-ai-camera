# 01 · 系统架构与数据流

## 1. 总览

系统运行在 RK3588（4×Cortex-A76 + 4×Cortex-A55，Mali-G610，3 核 NPU 6 TOPS）上，业务程序
`edgecam` 把「采集 → 硬解 → 图像处理 → 显示 / AI 推理」串成一条完全基于 **dma-buf 零拷贝** 的流水线：

```
                         ┌───────────────────────────── 用户态 edgecam（app/）─────────────────────────────┐
                         │                                                                                  │
  MIPI CSI / 码流源      │  V4L2 Capture        RKMPP Decoder            RGA (im2d)                          │
  (H.265/H.264)  ───────▶│  /dev/video0  ──▶  MppBufferGroup(DRM)  ──▶  NV12 dma-buf (4 帧池)               │
                         │   MMAP 4buf        mpp_buffer_get_fd          │            │                     │
                         │                                               │            │                     │
                         │                        ┌──────────────────────┘            └──────────────────┐  │
                         │                        ▼                                                   ▼  │
                         │           路 A：显示分支                                        路 B：NPU 分支     │
                         │   RGA: NV12→BGRA8888, 缩放+旋转                  RGA: fill(114) + NV12→RGB888   │
                         │   → BGRA dma-buf (3 帧池)                        letterbox 640×640, 缩放          │
                         │   → CPU 叠加检测框/触摸十字（OSD）                → 每核独占输入 dma-buf(×3)      │
                         │   → DRM PRIME import + page flip                 → RKNN rknn_run (core0/1/2)      │
                         │                                                   → 后处理/NMS → 更新 OSD 结果     │
                         │                                                                                  │
                         │  Touch input (/dev/input/eventX) → pointercal 变换 → OSD 触摸点                  │
                         └──────────────────────────────────────────────────────────────────────────────────┘
```

- **零拷贝链路**：解码输出、RGA 输出、NPU 输入、DRM framebuffer 全部是 dma-buf fd，CPU 不搬运一帧图像。
  唯一的 CPU 像素访问是 OSD 画框/触摸十字（每帧几 KB 的映射内存写入），不构成图像拷贝。
- **RGA 双路分流**：同一帧 NV12 被 RGA 分别处理成显示用 BGRA（带旋转）与推理用 640×640 RGB888（letterbox）。
- **NPU 多核按帧调度**：3 个 NPU 核各绑定一个 RKNN context、一块独占输入 dma-buf 与一个 worker 线程，
  空闲核认领当前帧，推理完成后提交下一帧，天然流水并行。

## 2. 模块与文件地图

| 层次 | 文件 | 职责 |
|---|---|---|
| 入口/配置 | `app/src/main.cpp`, `config.cpp` | 命令行解析、启动 Pipeline |
| 流水线编排 | `app/src/pipeline.cpp` | 主循环：采集→解码→RGA 双路→显示/提交 NPU；触摸轮询；统计 |
| NPU 调度 | `app/src/npu_scheduler.cpp` | 空闲核认领、按帧 round-robin 派发、在途 drain、每核统计 |
| 后处理 | `app/src/yolo_postprocess.cpp` | YOLOv5 raw logits → 框解码 → 按类 NMS → letterbox 反变换 |
| OSD | `app/src/overlay.cpp` | 检测框、触摸十字绘制；源→显示坐标（含 0/90/180/270 旋转） |
| 缓冲池 | `app/src/buffer_pool.cpp` | 引用计数池：`acquire()` 返回 `shared_ptr`，归零自动回池 |
| 硬件后端 | `app/src/hw/*.cpp` | V4L2、MPP、RGA、DRM、RKNN、dma-heap、触摸 input 的真实实现 |
| 模拟后端 | `app/src/sim/sim_backend.cpp` | 无硬件跑通整条流水线，输出 BMP 便于查看与回归 |
| 板级驱动 | `linux/drivers/gp7101_bl.c`, `gx_touch.c` | GP7101 背光、GT911 兼容触摸（out-of-tree 模块） |
| 设备树 | `linux/dts/rk3588-edge-ai-camera.dtsi` | 背光/触摸/DSI 面板节点参考 |
| 构建系统 | `buildroot/` | Buildroot external tree：驱动/应用包、overlay、启动脚本 |
| 模型 | `model/export_rknn.py`, `model/labels/` | YOLOv5→ONNX(raw head)→RKNN；COCO 标签 |

## 3. 零拷贝数据流（fd / 内存归属）

```
              ┌── dma-buf A: 码流包（V4L2 MMAP，非 dma-buf，MPP 拷贝进内部 packet 缓冲）
              │
V4L2 mmap ────┘
   │  PacketView{data,size,pts,owner}
   ▼
MPP decode_put_packet/decode_get_frame
   │  MppBuffer(MPP_BUFFER_TYPE_DRM) ── mpp_buffer_get_fd() ──▶ fd_out
   │  MppFrame 生命周期绑定 DmaBuffer 的 deleter（最后一个引用释放才 mpp_frame_deinit）
   ▼
DmaBuffer{fd=fd_out, NV12, stride=mpp hor_stride, vstride=mpp ver_stride}
   │
   ├──▶ 路 A：RGA importbuffer_fd(fd_out) → improcess(NV12→BGRA, scale, rot) → 写入 display dma-buf
   │           DRM: drmPrimeFDToHandle(display_fd) → drmModeAddFB2(XRGB8888) → drmModePageFlip
   │           （flip 完成后才释放上一帧的 BufferPtr，3 缓冲池避免覆盖在屏帧）
   │
   └──▶ 路 B：RGA importbuffer_fd(fd_out) → fill(dst, 0x72727272) + improcess(NV12→RGB888, letterbox)
               写入 npu-input-coreN dma-buf（每核独占，用前必须已空闲）
               RKNN: rknn_create_mem_from_fd(ctx, npu_input_fd) + rknn_set_io_mem
               → rknn_run → rknn_outputs_get(want_float=1) → 后处理（CPU 只读输出张量，~25KB×3 的 float 输出）
```

| 阶段 | 缓冲 | 分配者 | 生命周期/释放 |
|---|---|---|---|
| 码流采集 | V4L2 MMAP ×4 | V4L2 驱动 (`REQBUFS`) | `dequeue` 取、`requeue` 还；MPP 拷贝码流后立即归还 |
| 解码输出 | MPP DRM 缓冲组 | RKMPP (`MPP_BUFFER_TYPE_DRM`) | `DmaBuffer` 引用计数归零 → `mpp_frame_deinit` 还 MPP |
| 显示缓冲 | dma-heap `system-uncached-dma32` ×3 | `BufferPool("display")` | 入池；DRM `current_` 持有在屏帧，被下一次 flip 替换时归还 |
| NPU 输入 | dma-heap ×3（每核一块） | `NpuScheduler::start()` | 常驻，核空闲才能被 RGA 重写 |
| DRM FB | `drmModeAddFB2` 缓存 | `DrmDisplay`（按 DmaBuffer 指针缓存） | 进程退出时 `RmFB` + `drmCloseBufferHandle` |

### 3.1 为什么这样设计

1. **MPP 输出缓冲组用 `MPP_BUFFER_TYPE_DRM`**：`mpp_buffer_get_fd()` 直接给出 dma-buf fd，
   RGA/RKNN/DRM 都能 import，避免 `mpp_buffer_copy` 之类的 CPU 拷贝。
2. **DmaBuffer 生命周期即 MPP 帧生命周期**：自定义 deleter 保证 RGA 还在用这个 fd 时，
   MPP 不会回收并复用这块解码缓冲（否则会出现花屏/撕裂类竞态）。
3. **显示缓冲引用计数 + `current_`**：DRM 扫描输出是异步的；若 buffer 在 flip 后立即回池，
   RGA 可能往正在扫描的帧上写。`DrmDisplay` 持有当前在屏 `BufferPtr`，翻页完成后才释放旧帧。
4. **每核独占 NPU 输入缓冲**：RGA 写某核输入缓冲前，必须先 `acquire_slot()` 确认该核空闲
   （上一帧的 `rknn_run` 已取走数据，且该缓冲不再被 NPU 读取），因此不需要额外的 fence/拷贝。
5. **缓冲池带超时**：显示池/空闲核等待超时（200ms）时丢帧并打印，避免下游卡死拖垮采集。

## 4. 线程模型与同步

```
主线程（Pipeline::run）
  ├─ poll_touch()：非阻塞读 input_event，更新 touch_points_
  ├─ source.dequeue() → decoder.decode() → FramePtr（NV12 dma-buf）
  ├─ 显示分支：display_pool.acquire() → RGA blit → overlay → display.present()（阻塞等 vblank flip）
  └─ NPU 分支：sched.acquire_slot() → RGA fill+blit(letterbox) → sched.submit(cb)
                                                          │
                                                          ▼
NPU worker 线程 × N（N = npu_cores，默认 3）
  rknn_run(core i) → rknn_outputs_get → postprocess_yolov5 → on_infer()
  → 更新 last_dets_（det_mu_ 保护） → 释放该核 busy 标志（slot_m_ / slot_cv_）

退出：sched.drain_and_stop() 等所有 busy 清零 → 停止并 join worker
```

- 显示分支与 NPU 分支在主线程串行提交，但 NPU 推理在 worker 中异步完成，因此推理吞吐 ≈ N × 单核吞吐。
- 若 `fps=30` 且单核推理 12ms：三核可并行处理 3 帧，远高于 30fps 需求，OSD 最多滞后 1~2 帧。
- `on_infer` 在 worker 线程执行，只做结果快照与日志，不阻塞 worker。

## 5. YOLOv5 后处理契约（与 `model/export_rknn.py` 一致）

- 模型输出 3 个 NCHW float 张量：`[1,255,80,80]`（stride 8）、`[1,255,40,40]`（stride 16）、`[1,255,20,20]`（stride 32）。
- 通道排列 `anchor-major`：通道 `a*85 + k`，`k = 0..3` 为 `tx,ty,tw,th`，`k=4` 为 `obj`，`k=5+cls` 为类别 logits。
- **全部是 raw logits**，不解码、不 sigmoid：
  ```
  cx = (sigmoid(tx)*2 - 0.5 + gx) * stride
  cy = (sigmoid(ty)*2 - 0.5 + gy) * stride
  w  = (sigmoid(tw)*2)^2 * anchor_w[scale][a]
  h  = (sigmoid(th)*2)^2 * anchor_h[scale][a]
  conf = sigmoid(obj) * sigmoid(cls)
  ```
- 后处理按张量 `H/W` 反推 stride 来找到对应 anchor 组（不依赖输出顺序），再做按类 NMS、letterbox 反变换到源帧像素坐标。
- 输出顺序、类别数通过 `Config::cls_num` 控制（默认 80）。

## 6. 配置项（`edgecam --help`）

常用：`--mode hw|sim --source stream|camera --camera-dev --display-dev --touch-dev --model --labels
--npu-cores 1..3 --disp-w/--disp-h --src-w/--src-h --rotation 0|90|180|270 --conf --iou --frames --bench --no-npu/--no-display/--no-touch`。
完整说明见 `Config::usage()` 与 `docs/02-build-and-bringup.md`。

> 关于 `--source camera`：本项目的硬解链路以「V4L2 采集压缩码流」为主（`stream`）。
> 若摄像头模组直接输出 NV12（CSI/ISP raw），可新增一个 passthrough Decoder（直接把 V4L2 dma-buf
> 包成 Frame）复用后续全部链路，见 `docs/04-zero-copy-and-npu.md` 第 5 节优化方向。
