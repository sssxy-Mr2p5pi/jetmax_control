# JetMax 方案 B · 工作站假驱动验收

从工作站的 JetMax 控制工作树运行。EX 从原始指令单次绑定参数，A.E.B. 负责交付。模型回复由控制插件独立校验。B1 的公网端点为 SiliconFlow，模型为 `Qwen/Qwen3-VL-8B-Instruct`，输出为原生严格 JSON Schema。真实模型测试使用已配置的凭据。离线替身使用相同的协议和控制路径。

```bash
cd /home/sssxy/Projects/JetMax_Control_Worktree
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export EX=/home/sssxy/Projects/AstrEX_project_main/apps/AstrBotEX
export PYTHONPATH="$EX:$PWD:$EX/.venv/lib/python3.12/site-packages:/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
export AEB_CONTROL_DIR="$PWD/experiments/private/upper-adapted"
unset http_proxy HTTP_PROXY https_proxy HTTPS_PROXY all_proxy ALL_PROXY

/usr/bin/python3 experiments/fake_matrix.py --provider fixture --group B1 --domain 199
/usr/bin/python3 experiments/fake_matrix.py --provider live --group B1 --domain 192
```

两次命令各自启动本地假驱动。每次生成新的运行目录，`trials.jsonl` 保存原指令、模型填写的字段、ROS Goal、驱动会话及分段时间。检查拒绝项时读取 `ros_send_attempts`。同一 Goal 的物理结果应从 `state_confirmation` 判断；模型生成动作 JSON 只是绑定阶段。真实 B1 运行器核对实际连接对端的物理出口，记录 TLS 和连接复用信息。冷请求的等待时间可用 `B1_DEADLINE_MS` 设置。

## 新渲染 RGB 的视觉验证

工作站已有 JetMax MuJoCo 模型和虚拟环境。输出目录应使用本轮新路径。省略 `--live` 时只生成六张对照图。带 `--live` 时各机位、各姿态默认向同一 Qwen 服务发送五张新渲染图。运行器保持锁腕，分别设置空爪张开、空爪闭合、30 mm 方块位于两垫间三种姿态。该试验可评估单帧判读；动态夹持力需另外测量。

```bash
SIM=/home/sssxy/Projects/AstrEX_project_main/dev/jetmax/work/search_sim
MJ=/home/sssxy/Projects/Mujoco_Isaacsim_simtosim_policy
MUJOCO_GL=egl "$MJ/.venv/bin/python" "$SIM/qwen_joint_vision.py" "$SIM/runs/qwen-vision-$(date +%Y%m%d-%H%M%S)" --live
```

[本次工作站假驱动和仿真验证](runs/20261203-plan-b-fake/REPORT.md)
