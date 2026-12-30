# 固定腕采集与标定

所有测量和录像保存在实例私有目录。初次配置使用 `observe`，令 `capture_timing_verified=false`，保持四轴锁定和动作端口关闭。样例、测试夹具与旧设备的测量值都不能作为新设备的运动许可。

## 数据路径

1. 使用独立的 ROS 驱动和已核对的同版消息。关节状态使用 `/jetmax_hw/<关节>/state`。只有驱动拥有总线。
2. Gemini 可由现有 ROS 采集进程提供，或使用 [publish_gemini.py](../../vision/jetmax-dual/gemini/publish_gemini.py) 独占相机。它需要 Orbbec SDK、ROS 2 和明确的设备序列号，按工厂参数配准深度，发布同一标识的 RGB、深度和内参。两种采集方式不能同时占用相机。
3. [nano_bridge.py](../../vision/jetmax-dual/gemini/nano_bridge.py) 只订阅传感器并写入本地观测。它要求指定 `--profile`、`--driver-config`、`--data-root` 和一种测量模式。使用 `--onboard` 时读取 [workstation.json](../../vision/jetmax-dual/deploy/fixed_wrist/workstation.json) 和 `vision/jetmax-dual/weights/` 下的可信权重。`--planner-socket` 模式需要外部已连接的测量进程，不能直接把离线回放文件作为回复。
4. [observe.py](../../vision/jetmax-dual/observe.py) 是另一种已有板端目录布局的观察入口，读取 `data/`、`evidence/factory.json`、环境变量 `DRIVER_CONFIG` 和原生 640×480 彩色与深度流。CPU 推理另需 ONNX Runtime、`onnx/models.json`、两个 ONNX 模型及已安装插件的源权重。配置和证据必须单独准备。该入口不会开启控制端口。
5. EX 实例的 `profiles/default/jetmax_real.json` 保存本机的 `fixed_wrist` 参数。采集输出与该配置共享实例数据根。相机身份、模型摘要、三轴读数、夹爪状态、曝光时序和驱动配置都要匹配。标定不全时只允许诊断。切换配置后重新开始采集。

## 离线工具

从仓库根目录执行。依赖 NumPy 和 OpenCV，拟合夹爪 CAD 另需 SciPy。标定输入格式见 [survey.example.json](survey.example.json)。先收集独立测量和留出验证样本，分别核对相机外参、关节方向、台面、TCP、夹指和开闭曲线。表中的空值必须由实测补齐。

```bash
python3 -m scripts.calibration.calibrate survey.json camera-fit.json --section cameras
python3 -m scripts.calibration.calibrate survey.json mechanical-fit.json --section mechanical
python3 -m scripts.calibration.checkerboard inputs.json board-fit.json
```

`scripts.calibration.capture_readonly` 需要已加载的 ROS 消息和现场传感器，只采集图像及关节反馈。`import_wrist` 转换腕部采集，`fit_gripper_cad` 拟合实测开闭数据。所有工具均不请求动作或修改实例授权。

## 复盘

以下命令使用已保存的输入，路径均为示例。每个 `frame-*` 目录包含 `capture.json`、`rgb.jpg`、`depth16.png` 和 `depth_m.npy`。脚本验证摘要并重新计算深度配准，有效掩膜须一致，偏差不得超过 1 mm。只有配对的原始数据才能完成此项复核。

```bash
export PYTHONPATH="$PWD:$PWD/vision/jetmax-dual${PYTHONPATH:+:$PYTHONPATH}"
python3 -m gemini.archive_inputs --rgbd /path/to/captures --out /path/to/verified
python3 -m scripts.calibration.workstation --replay /path/to/verified/input.jsonl \
  --weights /path/to/weights --profile /path/to/jetmax_real.json --output /path/to/review
python3 -m scripts.calibration.review_video /path/to/review --fps 2
```

工作站默认用 CPU。可在独立配置的 `enabled` 对象内分别关闭 `general` 或 `task`。关闭 `task` 同时关闭夹指输出。部分模型和回放结果仅用于观察。回放不连接板端，输出会清除曝光授权及规划套接字。视频导出需要支持 H.264 编码的 FFmpeg，原图与标注并排，帧身份写入 `video-index.json`。
