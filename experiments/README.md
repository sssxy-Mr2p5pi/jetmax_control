# JetMax 控制链路对照实验

当前 JetMax 使用 B1，即 EX 直连 SiliconFlow 的 Qwen 原生 JSON Schema。工作站假驱动的当前入口见[方案 B 验证](PLAN_B.md)。下文保留此前 A、B1、B2 试验的环境与历史结果。

实验根目录是 `/home/sssxy/Projects/JetMax_Control_Worktree`。开发机已完成离线基线，覆盖 A.E.B、EX、ROS 2 Action 客户端和假驱动。[离线结果](OFFLINE_ACCEPTANCE.md)

11 月 27 日，Nano 用两张固定相机图完成硅基流动 B1 与 AutoDL RTX 5090 自托管 B2 的 40 次 T2 对照。按同题配对，5090 的文本和图文请求分别快 1.124 秒、1.040 秒（中位数）。[11 月 27 日实测结果](runs/20261126T171733Z-autodl5090-t2/REPORT.md) · [部署与复跑](AUTODL_T2.md)

随后用同一对夹爪原图进行了两轮 4B 与 DeepSeek 直发对照。4B 文本动作 0/20、图文 14/20，DeepSeek 40/40。硅基流动连接复测十次，最大 6.024 秒。[两轮逐题结果与慢请求诊断](runs/20261126T175255Z-t2-4b-deepseek/REPORT.md)

11 月 25 日的真机试验使用 A 和 B1，经无线网直连国内 API，Tailscale 用于 SSH 管理。[Nano 路由与 TLS 实测](runs/20261125T144427Z-nano-direct-ab/direct-network.json)

2026-11-25 真机完成 80 次夹爪 PWM 写入，EX 完成 79 次。两路 YOLO 保持暂停。[国内直连对照与实机分段耗时](runs/20261125T144427Z-nano-direct-ab/REPORT.md)

随后单测 EX 调度开销，Nano 假驱动中从参数绑定到 ROS 提交的中位数由 132.96 ms 降至 101.70 ms。[提交前耗时、优化复测与该次候选包](runs/20261125-submit-latency/REPORT.md)

开发机和 Nano 分别完成 10 对 T2 合成图文请求，A 和 B1 接收端的 JPEG 均与归档一致。现场相机机位仍待确认。[视觉请求原图复核与配套候选包](runs/20261125-camera-evidence/REPORT.md)

两组的 20 条固定测试题及已有 80 条真机记录已逐条复核，EX 确认与驱动回读单独计时。[验收与计时复核](runs/20261125-trace-audit/REPORT.md)

## 真实模型从哪里接入

| 路线 | 谁生成动作参数 | 配置位置 | EX 的模型请求数 |
| --- | --- | --- | --- |
| A | 当前 AstrBot 对话模型（用户选择 DeepSeek）调用 EX 公布的一个关节工具 | AstrBot 的「模型提供商 → 对话」与当前配置的「对话模型」 | 0 |
| B1 | 硅基流动 Qwen3-VL-8B-Instruct | 候选 EX「决策 → 结构化模型」，或本机实验的私有 Key 文件 | 1 |
| B2 | AutoDL 5090 上的 Qwen3-VL-8B-Instruct | Nano 的 SSH 本地转发 `127.0.0.1:18000/v1`，本次用于固定图回放 | 1 |

B1 使用 `https://api.siliconflow.cn/v1` 和模型 ID `Qwen/Qwen3-VL-8B-Instruct`。模型卡列出图像输入与 JSON Mode 支持。本预设请求 `json_object`，EX 收到结果后逐项验证关节、模式、单位、参数、许可范围与图像来源。Nano 已从账号的模型列表查到该模型。推理和动作延迟按各次试验的记录统计。[官方模型卡](https://www.siliconflow.com/models/qwen3-vl-8b-instruct) · [国内 API](https://api-docs.siliconflow.cn/docs/api/chat-completions-post)

在这台开发机上，可以将自己的硅基流动 Key 单独一行写入 [本机实验凭据入口](private/siliconflow.key)，权限为 `0600`。该文件排除于 Git 和候选发布包之外。EX 管理页面由对应 EX 实例保存凭据。AstrBot 路线使用它自己的提供商配置。按本轮选择，上层 A 接 DeepSeek。用本实例管理员账号登录 Nano 的 AstrBot 管理页面（默认端口 6186），打开「模型提供商 → 对话 → 新增 → DeepSeek」，填写 DeepSeek 的 Key 和 `https://api.deepseek.com/v1`，保存并获取模型。在「配置文件 → AI → 模型 → 对话模型」选择已启用的模型。上层视觉对照需选用账号中支持图像输入的模型。本次独立实例的默认提供商配置为 `deepseek/deepseek-flash`。[AstrBot 接入说明](https://docs.astrbot.app/providers/start.html) · [DeepSeek 模型和输入模态](https://api-docs.deepseek.com/zh-cn/api/list-models/)

A 路线用随仓库提供的 [AstrBot 工具插件](../plugins/astrbot/astrbot_plugin_jetmax_tools/README.md)。管理员可显式开启同机实验接口，运行器通过 `--upper-generator scripts.astrbot_trial_client:generate` 使用该会话的模型。每条记录保留上层生成耗时、模型标识及 EX 内部耗时。Nano 现场的 A.E.B 需使用与版本匹配的 [结构化动作补丁](../deploy/aeb-structured-actions.patch)。

## 在开发机复现

以下路径对应这台开发机。命令均从工作树开始。构建 ROS 包使用系统 Python。EX 虚拟环境提供 pyzmq，系统包提供 ROS 和 JSON Schema 依赖。

```bash
cd /home/sssxy/Projects/JetMax_Control_Worktree
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --packages-up-to jetmax_joint_nodes --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3)
source ros2_ws/install/setup.bash
export EX=/home/sssxy/Projects/AstrEX_project_main/apps/AstrBotEX
export PYTHONPATH="$EX:$PWD:$EX/.venv/lib/python3.12/site-packages:/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
export AEB_CONTROL_DIR="$PWD/experiments/private/upper-adapted"
```

本轮运行 A 和 B1，每组 20 条离线用例。运行器在独立的本机 ROS domain 启动假驱动，向 A 传入预置工具输出，向 B1 的本机 HTTP 测试服务发送请求。实机阶段按选定组核对完整 20 条记录、ROS Goal ID 与驱动会话。以前的三组归档也可逐组核对。

```bash
/usr/bin/python3 experiments/fake_matrix.py --provider fixture --group A --group B1 --domain 193
```

该命令在开始时打印本次的输出目录。将那一行路径设为 `RUN` 后，可用以下命令复核每条请求。评分器单列测试响应、真实模型与真机的结果。

```bash
/usr/bin/python3 experiments/score_trials.py "$RUN/trials.jsonl" --output "$RUN/score.json"
/usr/bin/python3 experiments/check_upper_bridge.py --aeb-source "$AEB_CONTROL_DIR"
```

凭据填写后，要先在假驱动上用真实的 B1 服务生成参数，可单独执行以下命令。它会向硅基流动发送 20 条指令，产生实际 API 调用。未启用真实驱动。

```bash
/usr/bin/python3 experiments/fake_matrix.py --provider live --group B1 --domain 193
```

`experiments/real_matrix.py` 默认只列出安排，例如 `/usr/bin/python3 experiments/real_matrix.py --group B1 --stage T1`。T1 是夹爪开闭，T2 是两机位、三种物理状态的逐帧视觉判断，T3 是连续动作，T4 是可选的底座局部微动。T2 为每张实际使用的 640×480 JPEG 保留哈希、来源、观测 ID，并配对同指令的纯文本请求。需要逐帧人工标签来判定真实准确率。T1/T3 只把驱动回报写入成功计作 PWM 写入，夹爪物理开度仍待独立观测。

## 文件位置

| 内容 | 工作树内的位置 |
| --- | --- |
| 新测试的逐条记录、评分、回归日志、候选发布包 | [runs](runs/) |
| 2026-10-31 起的控制验收 | [control_acceptance](archive/jetmax_system_migration/control_acceptance_20261031T063635Z/) |
| 旧 EX 部署检查、相机实验、夹爪实机基线 | [deployments](archive/jetmax_system_migration/deployments/) |
| 上次从指令到真机收尾的分段时间 | [夹爪测试全流程](archive/jetmax_system_migration/deployments/20261125T113254Z_jetmax_image_ab/empty-gripper/JetMax_夹爪测试全流程与分段耗时.md) |
| 同机试验凭据、现场 A.E.B 的本地接口样本 | `experiments/private/` |
| 本轮暂停下载的模型分片 | `experiments/models/incomplete/` |

已将原 `/data/shared/AsttEX_project_data/jetmax_system_migration/` 内与控制验收有关的 1,036 个文件（30,804,991 字节）和部署／视觉测试的 205 个文件（2,862,158 字节）迁到上表位置。迁移时逐文件比对了长度和 SHA256。AP、手机热点、整卡镜像及历史版本清理备份仍在原数据盘。相机预览继续使用 `scripts/camera_preview.py`，手动保存的原帧默认写入 `experiments/runs/camera-preview/`。

候选包包含两个 ROS 包、两个 EX 插件、AstrBot 上层工具、运行器及校验清单。可以在工作树运行 `python3 experiments/prepare_candidate.py --ex "$EX" --aeb "$AEB_CONTROL_DIR"` 生成。Nano 上的构建脚本面向 Humble。部署时两个 ROS 包须成套重建，令 EX 和驱动对 `JointState` 的字段定义一致。
