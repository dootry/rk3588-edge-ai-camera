# 04 · 零拷贝链路与 NPU 多核推理

## 1. dma-buf 零拷贝的三个关键点

| 环节 | 代码位置 | 做法 |
|---|---|---|
| 分配 | `app/src/hw/dma_allocator.cpp` | `/dev/dma_heap/system-uncached-dma32`（回退 `system-uncached`/`system`/`linux,cma`）`DMA_HEAP_IOCTL_ALLOC` + `mmap`，返回 `{fd, vaddr, size, stride}` |
| 解码输出 | `app/src/hw/mpp_decoder.cpp` | `mpp_buffer_group_get_internal(&grp, MPP_BUFFER_TYPE_DRM)` → `MPP_DEC_SET_EXT_BUF_GROUP`；每帧 `mpp_frame_get_buffer()` → `mpp_buffer_get_fd()` 即 dma-buf fd |
| 消费端 | RGA / DRM / RKNN | 全部只接收 fd：`importbuffer_fd`、`drmPrimeFDToHandle`、`rknn_create_mem_from_fd`，不调用任何 CPU 拷贝 API |

### 1.1 dma-buf 分配注意点
- **优先 uncached 堆**：`system-uncached-dma32` 同时满足「CPU 写 OSD 后 DRM 可见」和「32 位 DMA 地址」
  （部分硬件单元有 DMA32 限制）。若板卡只有 `system`（cached），CPU 写显示缓冲后显示端可能看到旧数据，
  需要 `DMA_BUF_IOCTL_SYNC` 或改用 RGA 绘制 OSD。
- **宽高对齐**：RGA 对 RGB 类输出宽度要求 16 像素对齐；显示/NPU 分辨率请选择 16 的倍数
  （640/800/1280 等）。`DmaBuffer.stride = width * bpp`（NV12 时为 `width`）。

### 1.2 MPP 解码与生命周期
```cpp
// app/src/hw/mpp_decoder.cpp（节选）
mpp_buffer_group_get_internal(&frm_grp_, MPP_BUFFER_TYPE_DRM);
mpi_->control(ctx_, MPP_DEC_SET_EXT_BUF_GROUP, frm_grp_);
...
MppBuffer buf = mpp_frame_get_buffer(frame);
db->fd = mpp_buffer_get_fd(buf);            // 直接得到 dma-buf fd
db->stride = mpp_frame_get_hor_stride(frame);
db->vstride = mpp_frame_get_ver_stride(frame);
return BufferPtr(db, [frame](DmaBuffer* p) mutable {
    MppFrame f = frame;
    mpp_frame_deinit(&f);                   // 下游用完（引用计数=0）才归还 MPP
    delete p;
});
```
要点：
- `mpp_frame_deinit()` 会把帧还给解码器内部缓冲池，若过早调用，MPP 下一帧可能复用同一块内存，
  导致 RGA 读到新帧内容（撕裂/错帧）。绑定到 `BufferPtr` 的 deleter 是最稳妥的做法。
- `decode_put_packet` 返回非 OK（包队列满）时，先把 `decode_get_frame` 取出的帧放入 `ready_` 队列再重试，
  避免丢帧/乱序。
- `mpp_frame_get_info_change()` 为真时（首帧/分辨率变化）重新下发 `MPP_DEC_SET_EXT_BUF_GROUP` 并继续取帧。
- 码流包由 V4L2 MMAP 缓冲提供，MPP 拷贝进内部 packet 缓冲（码流体积小，这不属于图像拷贝），
  随后立刻 `requeue`。

### 1.3 RGA im2d 的使用
```cpp
// app/src/hw/rga_processor.cpp（节选）
rga_buffer_handle_t h = importbuffer_fd(buf->fd, size);
rga_buffer_t b = wrapbuffer_handle(h, w, h, to_rga_format(fmt));
b.wstride = wstride_pix;   // 单位：像素（RGB: stride/bpp；NV12: Y 行字节数）
b.hstride = vstride;       // 单位：行

// letterbox 预填充 + 缩放/CSC 写入目标区域
im_rect full{0, 0, 640, 640};
imfill(dst, full, 0x72727272, 1);
im_rect srect{0, 0, src_w, src_h};
im_rect drect{pad_x, pad_y, resized_w, resized_h};
improcess(src, dst, srect, drect, IM_SYNC);                        // NV12 -> RGB888
// 显示：CSC + 缩放 + 旋转一步完成
improcess(src, disp, srect, drect, IM_HAL_TRANSFORM_ROT_90 | IM_SYNC);  // NV12 -> BGRA8888
releasebuffer_handle(h);
```
- `improcess(src, dst, srect, drect, usage)` 可在一个硬件任务内完成「源裁剪 → 缩放 → CSC → 写入目标偏移」，
  因此 letterbox 不需要两次处理（填充一次 + 缩放粘贴一次，共 2 个 RGA 任务）。
- 同步策略：`IM_SYNC` 标志使调用返回时任务已完成，主线程随后把该输入缓冲提交给 NPU/DRM 是安全的。
  若要做更深流水，可改用异步 release fence（后续优化方向，见 §5）。
- **SDK 版本差异**：部分 librga 2.x 只暴露 `im_handle_t` 形态的 `improcess(handle, ...)` / `imfill(handle, ...)`。
  此时仅需修改 `rga_processor.cpp` 中的三个调用（`im2d_create()` / `im2d_destroy()` 包裹），
  其余封装（`wrap_dmabuf`、句柄释放、格式映射）不变。
- 调试：`cat /sys/kernel/debug/rkrga/load`（若内核开启 RGA debugfs）可看到每个 RGA 调度器的负载；
  错误码通过 `imStrError(status)` 打印。

### 1.4 DRM PRIME 导入与显示同步
```cpp
// app/src/hw/drm_display.cpp（节选）
drmPrimeFDToHandle(drm_fd, buf->fd, &handle);
drmModeAddFB2(drm_fd, w, h, DRM_FORMAT_XRGB8888,
              {handle}, {buf->stride}, {0}, &fb_id, 0);
drmModePageFlip(drm_fd, crtc_id, fb_id, DRM_MODE_PAGE_FLIP_EVENT, &done);
// poll(drm_fd) + drmHandleEvent(page_flip_handler) 等待 done
current_ = buf;    // 旧帧在此释放：保证在屏缓冲不被缓冲池回收重写
```
- FB 按 `DmaBuffer*` 缓存（`drmModeAddFB2` 只做一次），显示池 3 帧轮转时零重复开销。
- 首次 `present()` 用 `drmModeSetCrtc` 点亮，之后全部 `PageFlip`。
- `drmSetMaster` 失败通常表示系统有 Weston/X 占用 master；部署时关闭显示服务或让 edgecam 作为唯一 DRM master。
- 显示格式：RGA `RK_FORMAT_BGRA_8888`（内存字节 B,G,R,A）对应 DRM `DRM_FORMAT_XRGB8888`（小端）。

### 1.5 RKNN 输入零拷贝
```cpp
// app/src/hw/rknn_core.cpp（节选）
in_mem_ = rknn_create_mem_from_fd(ctx_, input_buf->fd, input_buf->vaddr, in_attr.size, 0);
rknn_set_io_mem(ctx_, in_mem_, &in_attr);
rknn_run(ctx_, nullptr);
rknn_outputs_get(ctx_, n_outputs_, outs /*want_float=1*/, nullptr);
```
- 每个 NPU 核有独立的 RKNN context（同一模型 load 3 份），`rknn_set_core_mask(ctx, RKNN_NPU_CORE_0/1/2)`
  固定到物理核。
- 输入缓冲为 640×640 RGB888 dma-buf（RGA 写入），RKNN 直接按 dma-buf 取数，无 CPU 参与。
- 模型输入属性（由 `RKNN_QUERY_INPUT_ATTR` 得到）应为 UINT8 / NHWC / 640×640×3；`rknn.config` 的
  `mean/std` 归一化由 NPU 输入通路处理。**若上板发现输入未归一化**（检测全错），请核对：
  1. `model/export_rknn.py` 中 `mean_values=[[0,0,0]], std_values=[[255,255,255]]` 是否生效；
  2. 或把归一化烘进模型（export 前对模型加 `/255`）并改 `std_values=[[1,1,1]]`。
- 输出用 `want_float=1` 统一拿 float32（int8 量化模型由 runtime 自动反量化），便于后处理共用；
  如果追求极致，可用 `rknn_create_mem` + `rknn_set_io_mem` 输出零拷贝，再 `rknn_mem_sync(FROM_DEVICE)` 读取，
  但会增加版本兼容成本（见 §5）。
- 生命周期：`RknnCore::close()` 里先 `rknn_destroy_mem(ctx_, in_mem_)` 再 `rknn_destroy(ctx_)`；
  fd 由 dma-heap 分配器关闭，不重复 close。

## 2. 多核按帧调度（`NpuScheduler`）

```
状态：busy_[3]，rr_ 轮询游标，每核 worker{core, input dma-buf, queue, thread}

主线程（Pipeline）                        worker i
──────────────────────────────           ─────────────────────────────────
acquire_slot(timeout=200ms)
  ├─ 从 rr_ 起找第一个 !busy_[k]            （等待 job）
  ├─ busy_[k]=true, rr_=(k+1)%N
  └─ 返回 (k, input_buf_k)
RGA fill + blit(nv12 → input_buf_k)       （RGA 完成后主线程才 submit）
submit(k, seq, pts, lb, cb)  ──push──▶    core.run(input_buf_k, seq)
                                          postprocess_yolov5(outputs)
                                          cb(result)      → 更新 last_dets_
                                          busy_[k]=false；notify_all
```

- **为什么按帧粒度、每核独占缓冲**：NPU 一次 `rknn_run` 是同步接口（内部阻塞到任务完成），
  多核并行只能靠多 context + 多线程；若多核共享同一输入缓冲，RGA 写第 N+1 帧会覆盖第 N 帧数据。
  每核固定一块输入缓冲后，`acquire_slot()` 的 `busy_=false` 就等价于「该缓冲已空闲且上一帧推理已完成」，
  不需要额外同步原语。
- **负载均衡**：`rr_` 游标使三核按帧轮转；当某核较慢（busy）时会自动落到下一个空闲核，
  实际分布由推理耗时决定（sim 实测 core0=core1=core2=8/8/8）。
- **背压**：若三核全忙，`acquire_slot(200ms)` 超时后该帧只显示、不推理，并打印 `[npu] 等待空闲 NPU 核超时`，
  保证显示不卡顿、内存不无限堆积。
- **退出**：`drain_and_stop()` 等待所有 `busy_` 清零（在途任务完成并回调）→ 置 `shutting_down_` 阻止新提交 →
  唤醒并 join 所有 worker → `core->close()`。
- 备选方案：单 context + `RKNN_NPU_CORE_AUTO`（或 `RKNN_NPU_CORE_0_1_2`）由 runtime/驱动调度多核。
  优点是实现简单、只 load 一份模型省内存；缺点是应用层无法控制帧级并行度与每核统计，
  且调度不透明。本项目选择 per-core context 以显式实现「按帧调度」。

## 3. 后处理与坐标变换

1. **letterbox**（`compute_letterbox`）：`scale = min(640/src_w, 640/src_h)`，`resized = round(src*scale)`，
   `pad = (640 - resized)/2`；RGA 先填充 114 灰，再把缩放图写入 `(pad_x, pad_y)` 区域。
2. **解码**（`postprocess_yolov5`）：遍历 3 个张量，按 `H=640/stride` 匹配 anchor 组，先算
   `obj=sigmoid(obj_logit)`（< `conf_thres` 直接跳过，省掉 80 类循环），再取最大类别 logit，
   `conf = obj*sigmoid(cls_logit)`，解框、裁剪到画布内。
3. **NMS**：按 conf 降序，按类别做 IoU 抑制（`iou_thres` 默认 0.45），上限 100 个。
4. **反变换**：`x_src = (x_lb - pad_x) / scale`，clamp 到 `[0, src_w]`。
5. **OSD 映射**（`detection_to_display`）：源归一化坐标经 RGA 旋转的逆映射（90: `sx=1-ny, sy=nx`；
   180: `sx=1-nx, sy=1-ny`；270: `sx=ny, sy=1-nx`）到显示像素；检测框取四角映射后的包围盒。
   由于显示是「整帧拉伸到 disp_w×disp_h」，该映射与 RGA 的归一化旋转/缩放一致（sim 已用旋转 90° 对照验证）。

## 4. 零拷贝如何验证（上板）

```bash
# 1) CPU 占用：1080p30 全链路时，单核 CPU 应显著低于 memcpy 方案（目标 < 25% 单核）
top -H -p $(pidof edgecam)

# 2) dma-buf 统计：观察 dma-buf 数量稳定（显示池 3 + NPU 输入 3 + MPP 帧池若干）
ls /sys/kernel/debug/dma_buf/bufinfo 2>/dev/null && cat /sys/kernel/debug/dma_buf/bufinfo | head -40
#    或 cat /proc/self/fdinfo/<fd> 查看每个 dma-buf 的 size/attachments

# 3) 跟踪是否发生大块 copy：perf top 中不应出现 memcpy 占比异常；strace 无 read/copy 图像数据
# 4) 业务日志：--bench 时打印每分支 RGA/NPU 耗时与帧率，RGA 单帧耗时应在 1~3ms 量级
```

## 5. 进一步优化方向

| 方向 | 说明 |
|---|---|
| RGA 异步 fence | `improcess` 不带 `IM_SYNC`，用 release fence 交给 DRM 的 `IN_FENCE_FD` / RKNN 的 `rknn_run_extend.fence_fd`，主线程不再等待 RGA |
| 显示双缓冲异步 flip | `present()` 不等 vblank，用 flip 完成事件回收缓冲；进一步提升主循环吞吐（需保留 3 缓冲） |
| RKNN 输出零拷贝 | 用 `rknn_create_mem` 创建输出 tensor 内存 + `rknn_set_io_mem`，`rknn_run` 后 `rknn_mem_sync(FROM_DEVICE)` 直接读，省去 `rknn_outputs_get` 的拷贝与释放（收益约 1~2ms） |
| V4L2 多平面 / 导出 dma-buf | 若采集节点是 MPLANE 或支持 `VIDIOC_EXPBUF`，可让采集缓冲直接进 MPP/RGA，进一步省掉码流拷贝；`--source camera` 可加一个 passthrough Decoder 直接复用 NV12 dma-buf |
| 后处理优化 | 80 类循环前用 obj 阈值剪枝（已实现）；可对 class logits 用 NEON/SIMD 或只取 top-1；NMS 向量化 |
| 量化与模型 | int8 量化（校准集覆盖场景）可把推理耗时再降 30%~50%；YOLOv5s 640 在 RK3588 单核约 10~15ms（fp16）、int8 约 7~10ms 量级，三核并行可支撑 60fps 输入下的多帧并发（实际以实测为准） |
| 线程/调度 | 主线程与 worker 绑核（`sched_setaffinity`：主线程 A76、worker A76/A55 混合）、`SCHED_FIFO` 优先级、CPU/NPU governor 设 performance |
| 丢帧策略 | 输入帧率 > 处理能力时，主动跳过推理（保留显示）或丢显示帧，保证端到端延迟可控；当前实现为等待超时即跳过 NPU 推理 |
