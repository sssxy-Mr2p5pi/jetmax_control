# JetMax-Control

JetMax 真机的 ROS 2 驱动和 AstrBotEX 插件。Nano 使用 Ubuntu 22.04 / ROS 2 Humble，开发机使用 Jazzy。两个 ROS 包必须从同一版本一起构建，关节状态通过 `session_id` 区分驱动会话。

## Nano 上构建

从仓库根目录执行。构建机需要系统 Python、ROS 2、colcon 和包清单中的依赖。

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-up-to jetmax_joint_nodes --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

臂体三个动作的单位是舵机原始刻度，反馈来自总线回读。PWM2 夹爪的角度是写入命令，实际开度未知。固定腕配置见 [real.json](deploy/fixed_wrist/real.json)，默认仅观察。节点、启动参数和设备映射见 [驱动说明](ros2_ws/src/jetmax_joint_nodes/README.md)。本机 ROS 通信模板见 [部署说明](deploy/ros2/jetmax-local/README.md)。

## 控制端安装

控制端 EX 需支持外部元动作插件。在控制端构建并 source 同版本接口 overlay，再从该环境启动 EX。两个进程跨主机运行时要配置可互通的 ROS 网络和相同的 domain。

配套 [EX #11](https://github.com/Steven-Wang-120/AstrbotEX/pull/11)。[部署与打包](deploy/fixed_wrist/README.md)和[现场联调单](deploy/fixed_wrist/ONBOARD_FIELD_PLAN.md)均在本仓库。

从本仓根目录运行 `python3 scripts/package_plugins.py`。若只控制关节，安装 `dist/jetmax_joint.zip`。若要抓取，再安装 `dist/jetmax_basic_actions.zip` 并配置固定腕采集。移动底盘插件单独打包。默认不启用任何插件。

关节插件直接订阅四路 ROS 2 状态。控制不等 WorldState 心跳、订阅者或视觉模型。EX 可以按需读取每轴、目标和夹指的命名输出。旧版 `plugins/perception/worldstate` 留作兼容参考，不进入控制包。独立的 [Control #2](https://github.com/sssxy-Mr2p5pi/jetmax_control/pull/2) 可对接 EX 的通用观测服务。

**替换同 ID 的旧版**：先结束活动任务、停止 EX 实例。把实例数据目录中对应的两个插件目录和 `profiles/default/plugins_state.json` 备份到插件搜索路径之外。将旧目录移出搜索路径，在原分类和 ID 路径解压对应 ZIP，再从备份恢复各插件原有的 `config.json`（含 ROS 绑定）和文件访问权限。保留原启用状态文件，重启前核对配置；回退时停止实例，恢复备份的插件目录、启用状态及匹配的 EX 版本。不要将新版直接覆盖解压到旧目录中。

## 离线开发

在 Jazzy 环境构建并 source 上述 overlay。设置 `PYTHONPATH` 使系统 Python 能导入兼容版本的 `astrbot_ex` 和其依赖。在仓库根目录运行：

```bash
python3 -m pytest tests plugins/perception/worldstate/tests
cd ros2_ws
colcon test --packages-select jetmax_joint_nodes
colcon test-result --verbose
```

fake ROS 集成用例启动隔离 domain 的 fake 节点。测试 EX 的本地请求使用模拟传输。首次提交保存从原工作树逐文件核对过的导入版本。
