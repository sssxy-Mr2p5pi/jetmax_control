# JetMax 候选包

在新的目录中解包。以下命令从解包根目录运行。使用 Ubuntu 22.04、系统 Python 和 ROS 2 Humble。生成物在当前目录的 `ros2_ws` 和 `experiments/runs` 中。

```bash
sha256sum --check --quiet candidate.sha256
bash experiments/candidate_build.sh
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export PYTHONPATH="$PWD/ex:$PWD${PYTHONPATH:+:$PYTHONPATH}"
export AEB_CONTROL_DIR="$PWD/aeb"
mkdir -p experiments/runs
python3 experiments/check_upper_bridge.py --aeb-source "$AEB_CONTROL_DIR"
python3 experiments/fake_matrix.py --provider fixture
```

构建脚本检查消息字段和 `smbus2` 模块。请在测试用 Python 环境提供 EX 依赖，以及 `jsonschema` 和 Pillow。夹爪的反馈范围是驱动已写入的 PWM 角度，判断实际开合需独立的图像或现场记录。

`dist/jetmax_joint.zip` 和 `dist/worldstate.zip` 供 EX 安装。`dist/astrbot_plugin_jetmax_tools.zip` 供 AstrBot 主机安装。方案 B 通过 A.E.B 的现有文本接口交付指令。候选包的 `aeb/` 提供用于回环测试的三个协议模块。历史预填动作补丁只对应原方案 A。

### 打印测试用例

```bash
python3 experiments/real_matrix.py --group B1 --stage T1
python3 experiments/real_matrix.py --group B1 --stage T2 --pose 1 --physical-state empty_open
python3 experiments/real_matrix.py --group B1 --stage T4
python3 experiments/score_trials.py --help
```

真机阶段使用独立的 domain 87 和当次驱动会话。T1、T3 各执行二十条命令，每条收到匹配状态后才开始下一条。T4 需提供现场确认的 raw 窗口。T2 每次运行对应一个机位和一个物理状态，使用五张连续获取的独立 RGB 帧。当前方案 B（B1）对每帧发送一次图文请求；旧配对试验的纯文本记录仍可回放。该阶段仅填参和观测，不发送 ROS Goal。原始 JPEG 与对应请求记录一同保存，供复核机位和人工标签。

`python3 experiments/real_matrix.py --help` 列出现场会话、fake 测试目录、机位、人工标签和已授权模型的参数。方案 B1 固定使用 SiliconFlow 预设。试验进程从 `B1_API_KEY`、`SILICONFLOW_API_KEY` 或受保护的本机凭据文件读取密钥，正式 EX 从其凭据存储读取。

正式运动还需先运行所选上游模型和 fake ROS 的 20 条测试。分别用 `--fake-run` 和 `--live-fake-run` 指定协议夹具和该模型实测目录；程序核对组别、模型、配置指纹和逐条结果。方案 A 同时指定 `--upper-model`。T2 是纯观察测试，只需要协议夹具通过。

方案 B1 使用 `Qwen/Qwen3-VL-8B-Instruct` 的原生严格 JSON Schema。JetMax 在每次 POST 前核对已连接套接字的物理出口，包括复用连接。EX 对模型回复执行本地校验。上层和云端密钥由宿主提供。T2 开始时填入的人工标签属于机位和物理状态的初步记录；请复核各次保存的实际 JPEG，按 SHA256 给三个观测字段逐帧标注后再计算最终准确率。

复算运动耗时时，`ex_to_driver_state_ms` 从 EX 收到指令算到独立观察器收到匹配关节状态，`end_to_end_ms` 算到 EX 插件确认同一 Goal 成功。若驱动已经写入、EX 却返回 UNKNOWN，前者可以有值，后者记为缺失。真实模型和本地夹具使用相同的固定 20 题核对假驱动记录。

每个 T2 图文请求都记录 `request_image_sha256`。A 由 AstrBot 的本机试验入口对交给模型调用的 JPEG 计算，B1 记录请求内 JPEG 经 EX 校验的哈希。A 的控制端运行器和 AstrBot 试验插件须使用同一候选版本。评分器会解码归档 JPEG、核对 640×480、哈希与观测 ID，再按该图的人工标签评分。旧记录缺少请求哈希时显示证据缺失。

### 使用 Nano 现有的相机服务

相机服务在 domain 0 时，在运行 T2 的终端执行以下设置，并给现有的 T2 命令增加这两个参数。先与现场人员核对要发送的相机。下例选摄像头 2；摄像头 1 的主话题是 `/camera/color/image_raw/compressed`。

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# 加到 real_matrix.py --group B1 --stage T2 的完整命令末尾
# --camera-domain 0 --camera-topic /camera2/image_raw/compressed
```

完成现场确认后，程序为这一次 T2 运行订阅指定话题，将完整的 `sensor_msgs/msg/CompressedImage` 转到 domain 87 的独立话题。消息保留原始时间戳、坐标系、格式和 JPEG 字节。报告目录中的 `camera_source.json` 记录源和接收域、话题。等待第一帧超过 8 秒就退出，完成或中断时释放订阅。后续样本仍需满足既有帧龄、格式和哈希检查。相机已在 domain 87 的情形只需给出 `--camera-topic`。


### 背靠背测试中断后的记录

若操作员已复核一条 PWM 写入成功、EX 返回 UNKNOWN 的指令，T3 可在新的驱动会话使用 `--after-reviewed-trace <原 trials.jsonl>`。运行器核对已经下发的每个 Goal、模型、目标和驱动回执，只从第一个未发送的编号继续。原会话的 UNKNOWN 会保留，跨会话续跑无法用于证明连续 20 次无中断。

Nano 的 TF 卡账本基准可在候选环境执行 `python3 experiments/benchmark_ledger.py --output experiments/runs/nano-sqlite.json`。它只在该输出目录创建测试数据库。
