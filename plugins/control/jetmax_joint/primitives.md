# JetMax 关节元动作

[动作目录](primitives.json)定义四个动作的必填参数。[设备提供器](primitive_provider.py)处理自然语言和结构化绑定，调用方通过外部 EX 执行接口提交。

| 关节 | 绝对模式 `absolute` | 增量模式 `delta` |
| --- | --- | --- |
| `arm_base`、`arm_shoulder`、`arm_elbow` | `target_raw`、`duration_ms` | `delta_raw`、`duration_ms` |
| `gripper` | `target_deg` | `delta_deg` |

参数为整数。三轴位置单位为原始刻度，运动时间为毫秒。相对位置需用新鲜的实测读数换算，不能从图像推测位移、速度或持续时间。夹爪只报告 PWM 命令角。增量夹爪控制要求同一会话中由本插件确认的写入基线。

结构化输入包含 `joint`、`action_id` 和 `params`。例如，下列内容仅展示参数格式。

```json
{"joint":"arm_base","action_id":"jetmax_joint.arm_base.move_raw.v1","params":{"mode":"absolute","target_raw":550,"duration_ms":1000}}
```

具体设备可用范围由插件限制、驱动配置和当前授权共同决定。缺单位、关键参数或可靠观测时保留原因，不能自动补造数值。需要图像上下文时优先取板载同帧 JPEG，或按 `worldstate` 观测编号读取关联图像。无图时仍可处理独立关节指令。图像不能替代关节读数。

上层收到 `target_observed` 或 `command_written` 只代表对应关节操作的结果。抓取、放置是否成功还要由设备核验插件判断。更多要求见[关节控制](guide.md)。
