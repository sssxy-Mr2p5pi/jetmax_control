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

臂体三个动作的单位是舵机原始刻度，反馈来自总线回读。PWM2 夹爪的角度是写入命令，实际开度未知。夹爪实测命令范围为 0–90°（含端点），数值增大向内夹。节点、启动参数和设备映射见 [驱动说明](ros2_ws/src/jetmax_joint_nodes/README.md)。本机 ROS 通信模板见 [部署说明](deploy/ros2/jetmax-local/README.md)。

## 控制端安装

控制端 EX 需支持外部元动作插件。在控制端构建并 source 同版本接口 overlay，再从该环境启动 EX。两个进程跨主机运行时要配置可互通的 ROS 网络和相同的 domain。

从本仓根目录运行 `python3 scripts/package_plugins.py`。在 EX 的插件管理中安装 `dist/jetmax_joint.zip`（控制）和 `dist/worldstate.zip`（感知）。启用前配置 ROS 输入和动作端口。关节插件负责四个动作的绑定和反馈；worldstate 按观测 ID 提供末端相机图像。在 EX 的 OpenAI JSON 后端选择 SiliconFlow Qwen 预设并配置凭据。插件默认禁用。

**替换同 ID 的旧版**：先结束活动任务、停止 EX 实例。把实例数据目录中对应的两个插件目录和 `profiles/default/plugins_state.json` 备份到插件搜索路径之外。将旧目录移出搜索路径，在原分类和 ID 路径解压对应 ZIP，再从备份恢复各插件原有的 `config.json`（含 ROS 绑定）和文件访问权限。保留原启用状态文件，重启前核对配置；回退时停止实例，恢复备份的插件目录、启用状态及匹配的 EX 版本。不要将新版直接覆盖解压到旧目录中。

## 控制电脑上的相机实时预览

在带桌面的控制电脑上使用系统 Python、Tk、Pillow 的 ImageTk 模块和 OpenSSH。先确认 SSH 别名已配置密钥登录，主机密钥已核验。Nano 上运行现有 ROS 2 Humble 相机服务即可。

```bash
/usr/bin/python3 scripts/camera_preview.py --host jetmax
```

默认预览相机 2。点击「保存当前画面」会将显示的**原始 JPEG**、ROS 时间戳、机位备注和 SHA256 写入 工作树的 `experiments/runs/camera-preview/` 下独立的会话目录。可用 `--output` 更改保存位置，用 `--count 2` 在定格两个机位后退出。相机 1 的话题为 `/camera/color/image_raw/compressed`，可用 `--topic` 选择。若通过 Tailscale 连接已有 SSH 别名，可用 `--hostname` 和 `--host-key-alias` 指定连接地址及原先核对过的主机标识。取景只订阅所选话题，独立于 JEV 和运动控制。

控制链路对照实验的测试入口、历史记录位置和验证状态见[实验目录](experiments/README.md)。上层工具安装见 [AstrBot 关节工具](plugins/astrbot/astrbot_plugin_jetmax_tools/README.md)。

## 离线开发

在 Jazzy 环境构建并 source 上述 overlay。设置 `PYTHONPATH` 使系统 Python 能导入兼容版本的 `astrbot_ex` 和其依赖。在仓库根目录运行：

```bash
python3 -m pytest tests plugins/perception/worldstate/tests
cd ros2_ws
colcon test --packages-select jetmax_joint_nodes
colcon test-result --verbose
```

fake ROS 集成用例启动隔离 domain 的 fake 节点。测试 EX 的本地请求使用模拟传输。首次提交保存从原工作树逐文件核对过的导入版本。
