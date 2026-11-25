# 元动作与 JEV 接入

更新：2026-11-17。本轮提供本地代码；未运行测试、调用真实 JEV、部署到 Nano 或执行实机动作。
设备 profile 保持待定。原有控制开关、运动范围与停止逻辑保持原值。

## 四个元动作

目录位于同目录 `primitives.json`，也通过 `upper.capabilities.get` 的 `primitive_catalog` 返回。

| 关节 | EX 执行入口 | 自然语言输入参数 | 执行结果含义 |
|---|---|---|---|
| 底座 | `jetmax_joint.arm_base.move_raw.v1` | 绝对／相对 raw、时长 | 回读到达目标窗口 |
| 大臂 | `jetmax_joint.arm_shoulder.move_raw.v1` | 绝对／相对 raw、时长 | 回读到达目标窗口 |
| 小臂 | `jetmax_joint.arm_elbow.move_raw.v1` | 绝对／相对 raw、时长 | 回读到达目标窗口 |
| 夹爪 | `jetmax_joint.gripper.set_angle.v1` | 绝对／增量命令角 | PWM 命令写入完成 |

三个臂体的绑定参数为 `mode=absolute, target_raw, duration_ms`，或 `mode=delta, delta_raw, duration_ms`。
提交前，代码用当前有效回读计算相对目标，再映射为现有 `target_raw + duration_ms`。
夹爪直接使用现有 `mode + target_deg` 或 `mode + delta_deg`。增量基线仍由关节插件管理。

JEV 选择关节、模式、方向和原文中的数值候选，代码完成秒到毫秒的换算。
未提供的幅度、时长没有默认值，返回 `missing_fields`。臂体角度请求返回 `profile_pending`。
原始刻度没有转换成真实角度。夹爪命令角没有转换成实际开度。

## 输入与自动执行

沿用 control 通道的 `upper.steps.inject`。每个 `segments` 项只描述一个元动作。
段落的身份、顺序和重复请求处理沿用现有上层入口。

以下仅为输入示例，没有执行：

| 输入文本 | 绑定字段 |
|---|---|
| 底座移动到 650 raw，用 1 秒 | `mode=absolute, target_raw=650, duration_ms=1000` |
| 大臂增加 10 raw，用 500 毫秒 | `mode=delta, delta_raw=10, duration_ms=500` |
| 小臂减少 10 raw，用 1 秒 | `mode=delta, delta_raw=-10, duration_ms=1000` |
| 夹爪移动到 75 度 | `mode=absolute, target_deg=75` |
| 夹爪向外打开 30 度 | `mode=delta, delta_deg=-30` |

上述表格描述期望绑定，不表示真实模型结果或可运动范围。
臂体的“向上、向下、顺时针”等方向需要标定映射，本轮不推断对应 raw 的正负。
把“先动大臂再动小臂”拆成两个段落。单段包含多个动作时返回 `one_primitive_per_segment`。

参数齐全后，EX 在已有 execute 模式下提交 Goal。前一段下层执行完成后，才为下一段重新取状态和补参。
缺字段、调用错误、拒绝、失败、取消或结果未知会结束本批推进。不会自动重发运动。
控制未开启时返回已绑定参数及 `execution_disabled`；未设置范围时沿用执行层的拒绝结果。

`injected` 仍表示模型已收到输入。它不表示动作已经完成。
通过 control 通道的 `upper.primitives.get` 查询最近一批的补参和执行状态。
本机管理接口也提供 `GET /api/v1/ex/decision/primitives`，使用现有 EX 管理令牌。
结果包含批次、段落、Goal、命令 ID、实际提交参数和下层回执。
`completed` 表示该批元动作执行完成；`task_success_verified` 仍为 false。

## 默认视觉

补参请求默认读取已安装的 `worldstate` 插件。调用 `observations()` 后，按观测 ID 调用
`jpeg_for_observation()`。每次最多一张 JPEG，保留 `exact / lagged / missing` 与帧身份。

图像通过 multipart 文件部分和 `assets` 传给 JEV，并带
`TypeSafe-Danger-Zone-Images: true`。文本部分沿用原预算，图片请求总预算为 32 MiB。
使用既有 JPEG 字节，不新增采集、图片缩放或 base64 链路。
协议来源：[TypeSafe Images](https://docs.typesafe.ai/images)。

没有安装 worldstate、缺帧或取图失败时，标记缺图并继续发送文字和已有状态。
图文请求发出后若 API 拒绝，不再自动重试一份纯文本请求。
图像只提供上下文，不能补出未标定的角度、运动幅度或时长。

默认模型为 `jev-latest`。固定版本配置继续要求响应版本完全一致；latest 别名允许回显具体 Jev 版本。
保存响应中的实际模型名。补参期限至少 10 秒，沿用现有 JEV 服务地址和密钥引用。
已有实例的模型配置不会自动覆盖，需要在配置入口选择 `jev-latest`。

## 填写 JEV 密钥

方式一：打开本机 EX 页面，进入模型服务的 **Jev 配置**。
选择模型 `jev-latest`，在“供应商密钥”输入框填写密钥，然后保存。
保存与启用执行是两个操作；保存密钥不会调用模型或启动机器人。

方式二：在 `apps/AstrBotEX` 目录运行：

```bash
/usr/bin/python3 scripts/configure_jev_key.py --url http://127.0.0.1:8765
```

脚本依次隐藏输入 **EX 管理令牌** 和 **JEV API 密钥**。不要将密钥填入命令参数。
也可以用 `--admin-token-file` 指向当前 EX 实例的 `data/secrets/admin.token`，只隐藏输入 JEV 密钥。
脚本仅保存密钥，不修改模型配置，不调用测试接口，不启用执行。
远程 EX 可先通过 SSH 转发到本机端口，再使用转发后的本机地址。

底层入口为 `POST /api/v1/ex/decision/secret`。
请求字段为 `ex_session`、`expected_revision`、`provider="jev"`、`action="set"` 和 `value`。
会话与版本从同实例的 `GET /api/v1/ex/decision/config` 获取。
密钥由现有 SecretStore 写入当前实例的 `secrets/jev-*.secret`；工程配置不保存明文。

本轮没有填写任何真实密钥，也没有修改正在运行的实例配置。
