/usr/share/edgecam 目录说明
==========================

1. yolov5s_rk3588.rknn
   由 model/export_rknn.py 转换生成（RKNN Toolkit2），部署到这里。
   模型需满足 app/include/edgecam/postprocess.h 中的输出契约（3 个 raw logits 输出）。

2. coco_80.txt
   80 类 COCO 标签，每行一个类别名，由 edge-ai-camera 包自动安装。

3. 触摸标定
   首次部署后在板端执行 scripts/calibrate_touch.sh 生成 /etc/pointercal。
   edgecam 启动时读取该文件做坐标映射。
