# JetMax Control

JetMax 真机控制仓库。这里维护 ROS 2 驱动、关节回读、固定腕 RGB-D 感知、运动学、动作注册、JetMax 自然语言指令、抓放和效果核验。安装后六个插件默认关闭，驱动默认禁止运动。

## 仓库边界

[PR #4](https://github.com/sssxy-Mr2p5pi/jetmax_control/pull/4) 提供六个设备插件及控制接口。[PR #2](https://github.com/sssxy-Mr2p5pi/jetmax_control/pull/2) 补充统一心跳、双摄图像和逐源时效。[PR #3](https://github.com/sssxy-Mr2p5pi/jetmax_control/pull/3) 补充独立关节读回、固定腕采集、标定和真机执行能力。详见[合并记录](docs/integration.md)。

| 插件 | JetMax 负责的部分 |
| --- | --- |
| [jetmax_basic_actions](plugins/control/jetmax_basic_actions/guide.md) | 设备动作目录、技能、自然语言解析与模型请求、目标绑定、权限面板、搜索、接近、抓放和分段规划 |
| [jetmax_joint](plugins/control/jetmax_joint/guide.md) | 三个总线舵机和 PWM 夹爪、读回、受控动作、取消和停止证据 |
| [jetmax_perception](plugins/vision/jetmax_perception/README.md) | Gemini 双模型分割、夹指、目标编号、深度几何与曝光身份 |
| [worldstate](plugins/perception/worldstate/README.md) | 十四路独立 ROS 输入、双摄原图、同帧标注、健康和只读观测 |
| [jetmax_verifier](plugins/decision/jetmax_verifier/) | 用终态之后的同一来源证据判断效果。证据不全时返回未知 |
| [jetmax_navigation](plugins/control/jetmax_navigation/guide.md) | 可选底盘与导航绑定。对接站接口尚未验证，保持不可用 |

外部 AstrBotEX 需要提供 `control_extensions`、`start_bound_step`、受控 ROS 端口、会话和动作账本，以及 `SubscriptionInputs` 与统一心跳。AEB 负责上层通信，聊天宿主、通用 EX 服务和 AEB 实现均在各自仓库。直接读取关节无需相机、聊天端或已安装的 `worldstate`。模型给出的候选参数仍须通过设备校验和每段执行授权。

## 打包与接入

在仓库根目录用 Python 3.10 或更新版本执行下列命令。输出目录内已有同名压缩包时会拒绝覆盖。

```bash
python3 scripts/package_plugins.py --out dist/jetmax
```

生成六个 ZIP，每个包根目录都有 `plugin.json`。通过外部 EX 的插件管理器安装，类别按仓库中 `plugins/<类别>/<名称>` 选择。先验证接口和只读数据，按需单独配置订阅、发布与设备权限。ZIP 不携带实例配置、模型权重、标定、账本、图像或测试。升级时不要将旧的独立关节适配器、视觉伺服插件或两套旧检测器与本版并行绑定到同一设备。

- [ROS 2 驱动和消息](ros2_ws/src/jetmax_joint_nodes/README.md) 必须成套构建。板端面向 Jetson Nano 与 ROS 2 Humble。开发机可用 Jazzy 做隔离测试。
- [固定腕采集与离线标定](deploy/fixed_wrist/README.md) 说明外部权重、相机配置和回放方法。真机专用配置由部署方独立保存。
- [语言与动作资源](plugins/control/jetmax_basic_actions/resources/) 由设备插件加载。授权、取消与终态沿用 EX 的操作接口。关节到位、PWM 写入和抓住物体分别需要对应证据。

## 离线复核

先准备与外部 EX 匹配的 Python 依赖，以及 pytest、PyYAML、NumPy 和 OpenCV。将 `EX_ROOT` 指向含有 `astrbot_ex/` 的配套检出。在隔离环境的仓库根目录执行下列命令。组件测试只使用临时实例、合成数据和模拟端口。

```bash
export EX_ROOT=/path/to/AstrBotEX
bash scripts/check_offline.sh
```

ROS 2 构建和传输测试需额外使用一个无真机、无外部网络的独立环境。以下命令适用于已安装 Jazzy 开发包、colcon 及相应 Python 依赖的主机。测试只启动模拟后端。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=175
cd ros2_ws
colcon build --packages-select jetmax_joint_interfaces jetmax_joint_nodes \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
colcon test --packages-select jetmax_joint_nodes --return-code-on-test-failure
colcon test-result --verbose
cd ..
PYTHONPATH="$PWD:$EX_ROOT:${PYTHONPATH:-}" PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -B -m pytest -p no:cacheprovider -q -rs tests/test_jetmax_ros_integration.py
```

未加载 ROS 或未构建消息时，传输用例会跳过。验收应确认该用例实际通过。离线测试不能确认板端时延、相机精度、实际停稳或持物。
