# JetMax 关节指令与 Qwen 绑定

A.E.B. 通过控制通道的 `upper.steps.inject` 交付自然语言，每个 segment 描述一个动作。EX 使用 `openai_json`，向 SiliconFlow 的 `Qwen/Qwen3-VL-8B-Instruct` 发一次请求。输出采用原生 `json_schema`，`strict=true`。EX 校验模型返回的关节、动作、模式、整数、原文单位、方向和当前限位。执行插件按同一目标和会话的关节状态收尾。

| 关节 | 动作 ID | 绝对／增量参数 | 回执 |
|---|---|---|---|
| 底座 | `jetmax_joint.arm_base.move_raw.v1` | `target_raw`／`delta_raw` 和 `duration_ms` | 新鲜位置回读在容差内 |
| 大臂 | `jetmax_joint.arm_shoulder.move_raw.v1` | 同上 | 同上 |
| 小臂 | `jetmax_joint.arm_elbow.move_raw.v1` | 同上 | 同上 |
| 夹爪 | `jetmax_joint.gripper.set_angle.v1` | `target_deg`／`delta_deg` | `command_written` 及匹配的 PWM2 写入值 |

“底座绝对移动到 550 原始刻度，耗时 120 毫秒”使用 `absolute` 模式。“夹爪向外减少 6 度”使用 `delta` 模式，增量为 −6°。夹爪读取同一会话的最近写入值作为增量基线。PWM2 指令角的实测范围为 0°–90°，含端点。增加向内夹，减少向外开。夹爪实际开度和夹持状态需由画面或现场观察确认。

动作目录随 `upper.capabilities.get` 的 `primitive_catalog` 返回。输入缺少必要参数时，模型可返回 `{"action":null}`。程序在本地验证来源和范围。EX 拒绝的动作不会生成 ROS Goal。

## 相机与执行结果

纯文本绑定只发送用户指令和目录。启用 `require_image` 后，EX 校验同一观测的来源、帧时间和 JPEG 哈希，并在同一请求中附上原图。模型用 `jaw_posture`、`gap_visible`、`object_between_jaws` 分别描述夹爪姿态、指缝可见性和指间物体。查看模型判断时应同时核对原图与视觉三字段。动作执行结果仍由关节驱动确认。

## 配置

在 EX 的决策管理页选择 OpenAI 兼容服务并应用 SiliconFlow Qwen3 VL 8B 预设。官方端点为 `https://api.siliconflow.cn/v1`。使用该提供方自己的 Bearer 密钥引用；日志记录动作结果、模型名和计时。原生 Schema 失败时记录该请求的错误。复用连接的日志包含 `connection_reused` 和 `connect_tls_ms`。
