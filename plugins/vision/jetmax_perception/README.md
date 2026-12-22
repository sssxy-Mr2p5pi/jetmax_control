# JetMax Gemini 目标与夹指分割

在控制仓库根目录运行 `python3 scripts/package_vision.py --weights /path/to/weights --out dist`。它会生成独立的 `yolo.zip` 和 `jetmax_perception.zip`。权重从本地提供，校验值见 `detector.json`。源码不含权重。分发前应确认各权重和 Ultralytics 的许可条件。

在 EX 插件管理页上传所需 ZIP，默认关闭。推理环境需要与硬件匹配的 PyTorch、torchvision 和 requirements.txt 中的依赖。EX 主环境需要 numpy。将 python 指向推理环境的解释器。device 默认 cpu，验证后可以选择 cuda:0。板载整包的采集程序直接调用相同检测器，使用板载采集时请勿再启动一套重复推理。

| 权重 | 输出 |
| --- | --- |
| yolov8n-seg.pt | 通用实例分割，保留各类别 |
| best.pt | 一次分割方块、圆柱、杯子、瓶子、小纸盒和左右夹指 |

每帧运行两个模型各一次。七类模型的五类物体标记为 `task`，`gripper_left` 和 `gripper_right` 标记为 `pads`。夹指保留掩膜供几何测量使用，不分配目标编号。回执中的 `models.task` 和 `models.pads` 都记录 `best.pt` 的 SHA-256。使用配套的 `deploy/fixed_wrist/real.json` 进行模型来源核验。

通用与 Office 如果同时命中同一物体，框 IoU 至少 0.70 且掩膜 IoU 至少 0.65 时保留一个候选，另一类别放入 alternatives。HSV 主色来自掩膜内部。编号 number 仅用于本帧选择。短期 track_id 在来源切换、超时或匹配不唯一时更新。本版本没有新增历史表。

ROS 2 的 image 默认接收 /jetmax_real/gemini305/fixed_wrist/rgb/compressed。只接收 1000 ms 内的图像和结果。世界状态可以订阅 jetmax_perception.detections，其中包括编号、类别、颜色、框和置信度。轻量订阅不带掩膜。

运行 `python worker.py --stdio --device cpu` 可通过标准输入输出传递带掩膜的帧。每行传入一条 JSON，包含 identity、jpeg、sha256 和可选的 captured_ns。identity 包含 camera_id、source_epoch、stream_id 和 frame_id。Gemini 使用 camera1。jpeg 为原生 JPEG 的 Base64，sha256 对原始 JPEG 求值。result.objects 的 mask_png 保留原图分辨率。

EX 板载管线负责配准深度、补充未分类前景、估计可见尺寸及选择目标。此插件不控制机械臂，夹指边缘贴近也不能证明夹持力。
