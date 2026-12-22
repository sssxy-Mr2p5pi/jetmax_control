# 左右夹指分割

在控制仓库根目录运行以下命令。指定含两份已校验权重的目录。

```bash
python3 scripts/package_vision.py --weights "$JETMAX_WEIGHTS" --out dist
```

`jetmax_gripper_yolo.zip` 只含 `best.pt`。它只输出 `gripper_left` 和 `gripper_right`。可单独安装，也可和通用 `yolo.zip` 一起安装。两个插件均默认禁用。

独立模式下，配置 Python 环境、设备和 ROS 2 压缩图像端口。默认主题为 `/jetmax_real/gemini305/fixed_wrist/rgb/compressed`。夹指插件只使用遥测接口。TopicBus 输出为 `jetmax_gripper_yolo.detections`。WorldState 可读取 `plugin:jetmax_gripper_yolo:fingers`。超过 1000 ms 的结果失效。

板载抓取由采集进程运行同一个模型，保留掩膜，按曝光身份和 JPEG 哈希配对。此时保持独立推理插件关闭。[部署说明](../../../deploy/fixed_wrist/README.md)列出了开关、降级条件和证据字段。
