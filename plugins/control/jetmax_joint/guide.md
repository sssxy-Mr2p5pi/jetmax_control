# JetMax 关节控制

本插件把 EX 动作接到现有四关节 ROS 节点。框架管理 ROS 客户端和线程，节点独占硬件总线。
本插件不打开串口，不回零，不执行定位、逆解或抓放流程。

2026-11-17 新增自然语言元动作封装、JEV 默认视觉和自动提交接线。
输入、结果查询及密钥入口见 [元动作接入说明](primitives.md)。本次未运行测试或实机验证。
下面的 2026-11-04 测试记录仅覆盖当时的关节层版本，不覆盖此次新接线。

## 接口

| EX 动作 | 参数 | ROS 接口 | 完成含义 |
|---|---|---|---|
| `jetmax_joint.arm_base.move_raw.v1` | `target_raw`、`duration_ms` | `/jetmax_hw/arm_base/move` | 舵机回读达到配置的原始刻度窗口 |
| `jetmax_joint.arm_shoulder.move_raw.v1` | 同上 | `/jetmax_hw/arm_shoulder/move` | 同上 |
| `jetmax_joint.arm_elbow.move_raw.v1` | 同上 | `/jetmax_hw/arm_elbow/move` | 同上 |
| `jetmax_joint.gripper.set_angle.v1` | `mode`；绝对模式用 `target_deg`，增量模式用 `delta_deg` | `/jetmax_hw/gripper/set_angle` | PWM2 写入完成 |

这些名称是 EX 插件的执行入口。后续业务动作目录可映射到这些入口。
原始刻度不是弧度或毫米。夹爪命令角不是实测角度、开度、接触或力。
动作结果保留 `result_scope=joint_control`、`task_success_verified=false`。

同一关节忙时拒绝新目标。不同关节可以分别接受有限目标，总线仍逐笔发送。
插件不排队重放运动。同一命令的持久去重由 EX 账本负责。

## 配置与状态

默认配置关闭控制，运动范围为空，负载状态未知。
启用运动需要同时满足以下条件：

1. EX 插件和 runtime 已启用，动作具有可信 Goal 授权。
2. `joint_control.enabled=true`，并明确选择 `real` 或 `fake`。
3. 每个所用关节具有已核实的 `joint_control.limits`。
4. ROS 动作端口及停止服务端口的绑定已启用。
5. 现有关节节点启用了控制，并配置了自己的范围。
6. 状态来源、后端、反馈有效性和时效检查通过。

插件和节点分别检查范围。状态后端必须与插件配置一致。
真实范围必须单独核实，不能复制测试范围。插件不修改节点配置。
夹爪契约范围为 0–89 命令度，实际许可范围还受配置限制。
夹爪增量模式只使用本插件确认写入的基线。重启、来源变化或外部命令使基线失效。

各关节状态发布到 EX 内部的 `jetmax_joint.<joint>.state`。
状态明确区分实测原始位置、PWM 命令缓存和不可用的实测开度。
未知值使用状态及原因表示，不向 JSON 传入 NaN。

驱动每次创建硬件会话时生成 `session_id`，四个关节共用该标识。
状态中的 `session_id` 与 ROS 绑定代次共同标识来源。可用时另记录 DDS 发布者身份。
缺少 `session_id` 时拒绝运动。驱动会话变化使全部活动结果转为未知。
旧会话的迟到状态被丢弃。重新连接只接收状态，不重发旧目标。
时间记录表示主机接收时间，没有传感器采样时间戳。
反馈年龄包含来源报告的年龄和本地缓存时间，不包含未知的网络传输延迟。

## 取消与停止

取消请求关联原 ROS Goal UUID。停止服务的响应也必须关联该 Goal。
停止不松爪、不卸力、不返回起点。

| 情况 | 插件结果与处理 |
|---|---|
| 命令尚未送入 ROS，已从队列撤回 | 记录未发送证据，允许取消终态 |
| 节点明确报告写入前撤销 | 记录该 Goal 的撤销证据 |
| 臂体停止帧已写，空载窗口通过 | 记录有界停止证据；取消或失败结果由 EX 账本提交 |
| 停止窗口不通过、反馈过期或断线 | `unknown`，保留该关节记录与资源 |
| 共享通信写入失败或结果未明 | 冻结全部活动关节，不重发 |
| 夹爪写入正在进行时取消 | `unknown`，不宣称物理停止 |
| 夹爪写入已经正常完成 | `command_written`；不宣称夹爪已经停止或抓住物体 |

本轮批准的自动停止证明只适用于明确配置为 `unloaded` 的臂体：

- 从关联的停止写入结果之后观察 3 秒。
- 独立新回读覆盖至少 2.7 秒。
- 极差不超过 5 原始刻度。
- 窗口首尾各半秒的中位数差不超过 2 原始刻度。
- 反馈年龄或回读间隔超过 200 ms 时，当前窗口失败。

重复发布不增加样本数。窗口失败后不会自动移动窗口来寻找通过结果。
完整统计写入动作记录；`scope` 随停止证据保存和恢复。
`physical_stop_confirmed` 仍为 false。窗口通过不证明永久静止或负载保持能力。

EX 遇到未知结果仍暂停所有新任务。下层按关节持锁不绕过这条规则。
迟到证据不能把既有 `unknown` 或 `timed_out` 改成 `canceled`。
`pending_stop_proof()` 供可信组合层读取已有证据。
只有账本已核销、现场已复核后，组合层才能调用 `acknowledge_reconciled_stop()`。
没有证明的未知结果继续持锁。共享通信故障需要检查并重建硬件会话。

EX 进程退出或网络中断不能保证立即停止机器人。既有节点仍按有限目标及本地期限处理。
本轮没有给底层增加网络租约，也没有把客户端失联解释成物理停止。

## 开发验证

纯软件检查在 `apps/AstrBotEX` 目录执行：

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest \
  tests.test_jetmax_observation tests.test_stop_evidence_scope \
  tests.test_jetmax_ledger_integration -v
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m pytest -p no:cacheprovider \
  tests/test_jetmax_joint_plugin.py tests/test_ros2_command_clients.py -q
```

真实 ROS 通信测试使用 `tests/test_jetmax_ros_integration.py`，底层必须是显式 `fake`。
这些测试不替代 Nano/Humble 部署或实机停止验收。

2026-11-04 本地验证结果：

| 检查 | 结果 |
|---|---|
| EX 关节插件、账本、停止证明及 ROS 客户端相关回归 | 213 项通过，无失败、错误或跳过 |
| 重建后的关节节点与接口测试 | 49 项通过，无失败、错误或跳过 |
| Jazzy 真实通信＋模拟硬件端到端 | 1 项通过；覆盖动作、取消、停止窗口、runtime 门禁与 EX 观测存储 |
| 生成契约及 A.E.B 副本 | 生成结果为最新，两份内容一致 |

关节节点整组测试退出时出现过两条 rclpy 对象销毁告警。相关退出测试单独复测通过，
端到端测试未复现；尚不能认定此告警已修复。所有运动测试均使用模拟硬件。

本轮保留现有机器人部署。后续试装须先停止旧的硬件所有者，再启动唯一的关节进程。
`jetmax_joint_interfaces` 和 `jetmax_joint_nodes` 已升至 0.2.0，状态消息新增 `session_id`。
部署前必须在参与通信的机器上重建两个包。旧版消息不能与新版混用。
当前局部验收范围不代表整机全行程范围。末端相机外参随机械臂运动，后续定位另行处理。

### Structured commands and RGB observations

The four tools advertised by `upper.capabilities.get` accept one action envelope each.
Use `joint`, the exact catalog `action_id`, and `params`. Arm amounts use integer
raw ticks and an explicit `duration_ms`. Gripper commands use integer PWM degrees.
Absolute commands specify a target. Delta commands need a fresh baseline from
the same driver session. The active plugin's configured limits also apply.

For vision, bind the worldstate `camera` port to the selected raw compressed RGB
topic (for the camera 2 setup, `/camera2/image_raw/compressed`). The structured
path returns a single fresh packet with its SHA256, source stamp, receipt time
and observation ID, independently of object detections. Record posture, gap
visibility and object presence in separate fields. A gripper success confirms
only the PWM write; measured opening and contact remain unavailable.
