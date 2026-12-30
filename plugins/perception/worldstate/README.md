# JetMax 世界状态插件

`worldstate` 0.4.0 使用外部 EX 的 `SubscriptionInputs` 和 10 Hz 心跳。插件默认禁用。每路订阅独立读取，最多同时进行一次读取。相机断流或某个端口阻塞时，其他来源仍可更新。停止运行或切换环境时清除旧图像、目标和会话缓存。

## 双摄视图

| 来源 | 内容 |
| --- | --- |
| `plugin:worldstate:camera1` | 基座 Gemini 原始 JPEG |
| `plugin:worldstate:camera2` | 腕部广角原始 JPEG |
| `plugin:worldstate:camera1_annotated` | 基座检测与同帧标注图 |
| `plugin:worldstate:camera2_annotated` | 腕部检测与同帧标注图 |

原图可独立读取。标注要求对应相机、流和帧号一致，来源未重启，数据新鲜且在配对窗口内。`pairing_window_ms` 默认 100。标注话题由外部检测源提供。轻量检测 Topic 不能代替标注 JPEG。普通光学坐标系名称不能证明同一帧。

## 十四个只读输入

| 端口 | 话题 | 诊断 `ok` 上限／`missing` 起点 |
|---|---|---|
| `camera` | `/camera/color/image_raw/compressed` | 600 ms／大于 1000 ms |
| `yolo_json` | `/yolo/json` | 800 ms／大于 1500 ms |
| `yolo_jpg` | `/yolo/jpg` | 800 ms／大于 1500 ms |
| `joint_base` | `/jetmax_hw/arm_base/state` | 150 ms／大于 300 ms |
| `joint_shoulder` | `/jetmax_hw/arm_shoulder/state` | 同上 |
| `joint_elbow` | `/jetmax_hw/arm_elbow/state` | 同上 |
| `joint_gripper` | `/jetmax_hw/gripper/state` | 同上 |
| `camera2` | `/camera2/image_raw/compressed` | 600／1000 ms |
| `yolo2_json`、`yolo2_jpg` | `/yolo2/json`、`/yolo2/jpg` | 800／1500 ms |
| `odom` | `/odom` | 800／1500 ms |
| `slam_tracking`、`nav2_active` | 待对接的只读 Bool 摘要，见绑定样例 | 800／1500 ms |
| `clock` | `/clock` | 800／1500 ms |

以上为诊断阈值。两阈值之间为 `stale`，无数据或解析失败为 `missing`。[端口绑定示例](bindings.example.json)需逐项核实。设置 `sensor_origin` 为实际来源。使用仿真时钟时还需绑定 `/clock`。来源时钟回退需重新建立会话，时效使用接收端单调时钟。

## 读取和时效

- `snapshot()` 与 `sources()` 分别返回聚合视图和逐源健康。`capture_observation(joint_max_age_ms=...)` 复制同一时刻的原图、摘要、接收时间、会话和代次。`read_view_source(output)` 读取上表中的单个相机输出。
- `observations()` 提供观测列表。`validate_target()` 校验目标引用。`jpeg_for_observation(observation_id)` 只返回原观测关联且仍有效的 JPEG。旧帧被覆盖后不会补用新图。`latest_jpeg()` 只用于预览。
- [只读关节归一化](joint_normalization.py)由设备仓库维护。关节年龄包含节点报告的 `receipt_age_ms` 和本地等待时间。重新发布同一 `received_at` 不生成新反馈。未知跨机传输延迟无法由主机收包时间推断。PWM 指令角不能代替实测开度。
- 关节插件的直接控制快照和本插件的显示快照各自维护来源与期限。心跳、视图读取、Topic 发布均不能刷新测量时间或授权动作。

## 发布与诊断

在 EX 中单独启用发布，并选择 `worldstate.snapshot` 和 `worldstate.health`。前者由数据变化、失效或会话重置触发，包含逐字段时钟。后者跟随上层心跳，不补发错过的周期。健康消息的 1000 ms TTL 只表示发布者在线。单条 JSON 上限为 256 KiB，错误见 `get_status()`。

`acceptance_recording` 默认关闭。临时开启后，插件在实例内的 `acceptance/events.jsonl` 保存限时诊断，最长 180 秒、最多 32 MiB。测试探针和这些记录不随 [ZIP](../../../README.md) 分发。
