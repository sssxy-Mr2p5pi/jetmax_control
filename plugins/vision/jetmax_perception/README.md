# JetMax Gemini 目标与夹指分割

通过[统一打包脚本](../../../scripts/package_plugins.py)生成 `jetmax_perception.zip`。插件默认关闭。[示例配置](config.example.json)中的图像订阅和检测发布也默认关闭，需按实例配置。EX 主进程只需 NumPy 和配套插件接口。

## 两种来源

| `source_mode` | 输入和输出 |
| --- | --- |
| `ros` | 由 EX 提供 `sensor_msgs/msg/CompressedImage` 订阅。默认话题为 `/jetmax_real/gemini305/fixed_wrist/rgb/compressed`。独立进程处理最新 JPEG，可按需发布 `jetmax_perception.detections` |
| `onboard` | 复用板端已配准的 RGB-D 和同次曝光的检测结果。读取当前实例的 `fixed_wrist` 目录和 `profiles/default/jetmax_real.json`，不再启动图像订阅或第二套推理进程 |

ROS 接入拒绝重复时间戳、模糊来源、超过 8 MiB 的 JPEG 及超过 1 秒的输入与结果。轻量检测 Topic 提供编号、类别、颜色、框和置信度，不传掩膜。它不会自动生成 `worldstate` 所需的两路 ROS 标注 JPEG。板载模式提供 `targets` 与 `fingers` 两个只读视图，核对配置、模型、图像和帧身份。

## 模型和环境

在独立推理环境中先安装适合平台的 PyTorch 与 torchvision，再安装 [requirements.txt](requirements.txt)。把 `python` 指向该解释器，`device` 默认使用 `cpu`。通过本地可信来源把文件放在已安装插件的 `models/` 下。权重不入库，加载前按 [detector.json](detector.json) 核对 SHA-256。缺文件或摘要不符会报错。分发前请核对权重和 [Ultralytics 许可](ULTRALYTICS_LICENSE.txt)。

| 文件 | 输出 |
| --- | --- |
| `yolov8n-seg.pt` | 通用实例分割，包括需排除的人员 |
| `best.pt` | 方块、圆柱、杯子、瓶子、小纸盒和左右夹指。单次推理产生 `task` 和 `pads`，两者使用同一权重摘要 |

每次曝光最多运行每个模型一次。相机、来源代次、流、帧号共同标记曝光。复用身份但更换图像时拒绝结果。夹指保留掩膜，不能成为编号目标。跨模型重复框以框 IoU 至少 0.60 和掩膜 IoU 至少 0.40 合并，备选类别保留在 `alternatives`。短期跟踪只复用唯一匹配，编号只供本帧选择。检测到人员时不会把重叠候选作为目标。

在插件目录执行 `python3 worker.py --stdio --device cpu` 可逐行输入 JSON。每行含 `identity`、`jpeg`、`sha256` 和可选的 `captured_ns`。身份含 `camera_id`、`source_epoch`、`stream_id` 和 `frame_id`。JPEG 用 Base64 编码，摘要对原始字节计算。输出的 `result.objects[].mask_png` 保留原图分辨率。

[固定腕采集说明](../../../deploy/fixed_wrist/README.md)列出了现场配置和离线工具。图像、检测或夹指间距均不能单独证明持物或形成运动授权。
