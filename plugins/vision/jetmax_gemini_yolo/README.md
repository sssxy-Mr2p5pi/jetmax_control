# JetMax Gemini 双模型分割

在 EX 插件管理页上传这个 ZIP。默认关闭。用独立 Python 环境安装适合硬件的 PyTorch、torchvision 以及 requirements.txt 中的依赖。EX 主环境需要 numpy。将 python 指向推理环境的解释器。device 默认 cpu，可按硬件改为 cuda:0。

在 ROS 2 环境核对 image 端口。默认输入是 /jetmax_real/gemini305/fixed_wrist/rgb/compressed，类型 sensor_msgs/msg/CompressedImage。启用插件并启动运行时。相机与接收端需使用已同步的系统时钟。程序丢弃超过 1000 ms 的图像和结果。世界状态中可订阅 jetmax_gemini_yolo.detections。EX 视图仅提供检测框、身份和置信度。

工作站还可运行 python worker.py --stdio --device cpu。每行传入一条 JSON，包含 identity、jpeg、sha256 和可选的 captured_ns。identity 需要 camera_id、source_epoch、stream_id 和 frame_id。Gemini 使用 camera1。jpeg 为原生 JPEG 的 Base64，sha256 对原始 JPEG 求值。输出 result.objects 的 mask_png 保留原图分辨率。原生画面请勿旋转。

detector.json 固定两个权重的 SHA-256。office-5cls.pt 只保留 cube 和 sim_block，best.pt 只保留 gripper_left 和 gripper_right。请用当地目标验证类别与召回率。本插件不发运动指令，也不提供深度标定或抓稳证明。
