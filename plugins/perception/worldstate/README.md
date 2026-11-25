# JetMax 世界状态插件

独立开发副本，2026-11-04。用于汇总感知与关节状态，并提供控制侧可读取的 D04 观测。插件通过 EX 内部 TopicBus 提供只读快照和健康心跳；控制端继续从 D04 `observations()` 取数。部署与实测结论见 `RESULT.md`。

本目录位于开发文档旁，不在现有插件扫描目录。插件 ID 为 `worldstate`，使用 EX 已支持的 `telemetry_provider` 类型，默认禁用。这里的 telemetry 只表示插件分类，不上传数据。实现不修改现有视觉、关节、决策插件源码。此次部署单独安装插件，并给 EX 加载已部署的关节消息 overlay。

## 已实现

- 订阅七个既有 ROS 输入：原始压缩图像、YOLO JSON、YOLO JPEG、四关节状态；不创建新的 ROS 话题或控制输出。
- 每源只留最新帧，读取时计算年龄；返回不可变的聚合视图。错误、缺源和源重绑均可见。
- 保留帧内目标身份与 YOLO 原始 ID，区分实测位置、命令目标和不可测量。
- 复用 EX 的 `ObservationStore`、`ObservationEnvelope` 及五字段目标校验，提供独立的 D04 只读适配。
- 检查图像与检测的 stream/frame，运行停止或重启后清缓存，不恢复旧目标。

本轮没有页面、运动接口、自动定位、跨帧目标关联或成功／停止判据。聚合器不保存回读历史，不能用它代替三秒停止窗口的采样器。

## 文件

| 文件 | 作用 |
|---|---|
| `plugin.json`、`main.py` | 声明七个只读端口，接 EX 现有插件生命周期 |
| `schema.py` | 校验 YOLO、JPEG 与关节输入，限制消息大小 |
| `store.py` | 最新槽位、健康、回读去重、图像关联与只读快照 |
| `adapter.py` | 转成已有 D04 观测外壳，核对目标引用 |
| `tests/test_world_state.py` | 离线替身、EX 格式与加载器兼容测试 |
| `DECISIONS.md` | 本次已确认选择、草案差异与接入边界 |
| `RESULT.md` | 测试结果和未验证项 |

## 输入与时间

| 端口 | 话题 | 诊断 `ok` 上限／`missing` 起点 |
|---|---|---|
| `camera` | `/camera/color/image_raw/compressed` | 600 ms／大于 1000 ms |
| `yolo_json` | `/yolo/json` | 800 ms／大于 1500 ms |
| `yolo_jpg` | `/yolo/jpg` | 800 ms／大于 1500 ms |
| `joint_base` | `/jetmax_hw/arm_base/state` | 150 ms／大于 300 ms |
| `joint_shoulder` | `/jetmax_hw/arm_shoulder/state` | 同上 |
| `joint_elbow` | `/jetmax_hw/arm_elbow/state` | 同上 |
| `joint_gripper` | `/jetmax_hw/gripper/state` | 同上 |

两阈值之间为 `stale`。没有数据或解析失败时为 `missing`，同时给出 `error`；雷达固定为 `missing/not_configured`。这些诊断不直接决定动作是否执行。

D04 观测 TTL 保持视觉 **10000 ms**、关节 **500 ms**。因此，诊断显示视觉 `missing` 时，已有 D04 帧可能仍在 10 秒 TTL 内。控制端仍须按动作契约核对目标、图像与其他条件；`validate_target()` 通过只代表已有目标引用校验通过，不是运动授权或任务成功。

年龄从 SDK 的 `received_monotonic_ns` 算起，排队等待不会被抹掉。关节还加上节点报告的 `receipt_age_ms`；同一个 `received_at` 重复发布，不会刷新回读年龄或增加 `feedback_seq`。`sources.*.age_ms` 是消息年龄，关节 `receipt_age_ms` 是主机回读年龄，两者都不是传感器内部采样年龄。未测得的跨机传输与视觉推理时延明确保留为限制，墙钟时间仅保留作来源记录。

位置、命令角及不可测量按 D04 五态表达。夹爪 `position_raw`、开度、角度不伪造实测；`last_written_deg` 和目标仅为 `command`。`physical_stop_confirmed` 不会由聚合器变成 true。

## 进程内调用

插件加载并启用后，通过现有插件 actor 调用，使用名称找到这个实例：

```python
slot = registry.get("worldstate")
view = slot.call("snapshot")             # 无任何有效输入时为 None
health = slot.call("sources")            # 即使 snapshot 为 None，仍可看缺源和错误
observations = slot.call("observations") # 既有 ObservationEnvelope 字典列表
```

`snapshot()` 是显示用聚合视图，使用只读映射及元组；需要 JSON 时，用本包 `schema.plain(view)` 转成独立副本。相同数据重复读取保持 `snapshot_id` 不变，仅年龄变化。这个编号不充当控制目标的 `observation_id`。

控制侧从 `observations()` 的 `jetmax.camera.front` 中构造既有五字段引用：

```python
vision = next(o for o in observations if o["source_id"] == "jetmax.camera.front")
obj = vision["data"]["objects"][0]  # 示例；真实调用先处理空列表、健康与对象选择
ref = {
    "observation_id": vision["observation_id"],
    "source_epoch": vision["source_epoch"],
    "stream_id": vision["data"]["stream_id"],
    "track_session": obj["track_session"],
    "object_id": obj["object_id"],
}
current, reason = slot.call("validate_target", ref)
jpeg = slot.call("jpeg_for_observation", vision["observation_id"])
```

`object_id` 为 `front-<帧号>:<帧内索引>`，`source_object_id` 保存原始 YOLO ID。新检测帧使旧引用失效；重复查询同一帧不会换观测 ID。聚合关节源为 `jetmax.joints`，四路缺失情况会保留，缺路时聚合外壳报错；现有逐关节控制源不受影响。

适配器内部使用一份私有 EX `ObservationStore`，不改正在运行的 `DecisionService` 存储，不把 TopicBus 作为控制输入。插件会另外发布显示与遥测用 Topic，D04 的 TTL 不使用 Topic 的发布时间。上述调用仅演示读取和校验；控制协调器接线还需在后续集成时完成。不要把这份私有存储的观测编号直接交给另一份存储验证。

## 图像与源身份

`latest_jpeg()` 只供人工预览，优先 YOLO 图像，缺失时退到原始相机图像。控制侧使用 `jpeg_for_observation(observation_id)`：只返回该观测已记录、且仍保留的那张 JPEG，不能用后来一张替代。

YOLO JPEG 的 `header.frame_id` 按最后一个冒号拆为 `stream_id:frame_id`；原始相机的 frame 名称只作来源记录。检测引用标明 `exact/lagged/missing`，lagged 保留图像自己的帧号。每源只有一帧，图像被覆盖或过期后返回 `None`。已经交给调用方的观测不事后补图，后来的图像只能用于下一份观测。

本地 YOLO 源码会持久化 `stream_id`，不能据它断定推理程序重启。插件用本次会话、ROS 绑定代次、发布者 GID 和可选上游 epoch 标记来源变化。若推理 worker 在同一 ROS 发布者内部重启且没有显式 epoch，本插件不能保证识别这一重启；输出会标明这个限制。最多保留 64 个已退役来源身份用于拒绝迟到帧，不缓存历史图像。

## 开发验证与后续接入

需要 Python 3.10+ 和当前主工程的 EX 源码，其中 D04 复用 `core/decision/observations.py`。关节归一化纯函数已随插件打包，不要求真机有新版 `core/control`；来源和哈希记录在 `NORMALIZER_SOURCE.json`。离线测试不要求安装 ROS，不启动 EX 服务、不连接机器人，也不读取生产配置：

```bash
cd /home/sssxy/Projects/AstrEX_project_main/docs/AstrEX_workingTree/jetmax_real_control/world_state_plugin
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH="..:/home/sssxy/Projects/AstrEX_project_main/apps/AstrBotEX" \
/usr/bin/python3 -B -m unittest discover -s tests -v
```

后续接入应使用开发／验收 EX 实例，加载本目录副本后显式开启插件与 ROS 输入绑定；沿用该实例已配置的 ROS 环境。插件不自行创建 ROS 节点、线程或更改 domain。真机旧 SDK 未提供发布者 GID 时如实标明，依赖绑定代次和可选的硬件 `session_id` 判断来源变化；详细实测见结果文件。

此轮部署获准短暂停顿。运动测试另需新鲜回读和现场确认；插件不会自行开放运动。

## Topic 发布

插件 ID 为 `worldstate`，版本为 0.2.0。启用插件不等于开放发布。通过插件管理 API 先启用，再单独提交发布设置：

```json
{
  "publish_enabled": true,
  "enabled_topics": ["worldstate.snapshot", "worldstate.health"]
}
```

- `worldstate.snapshot`：收到新源数据、源失效或会话重置时更新，同一处理轮次合并更新。无变化不重发。消息包含 `session`、`revision`、`active` 和 `snapshot`；各来源的 `seq` 与聚合发布 `seq` 不混用。
- `worldstate.health`：默认最高 10 Hz，包含来源身份、最近数据序号、接收时间与健康。`ttl_ms=1000` 只判断发布者是否仍在线。

底层消息沿用 `timestamp` 和 `seq`。每源 `stamp_ms` 是估计的主机接收墙钟时间，`received_monotonic_ns` 是 SDK 接收时间；都不是硬件采样时间。心跳不会增加源序号、生成新的视觉观测 ID 或延长动作 TTL。关节变化产生新聚合快照时，视觉数据可以仍是原帧。

七路 ROS 输入声明在 `ros2.ports`。顶层 `subscribes` 为空，因为此插件没有 TopicBus 输入。其他插件消费新 Topic 时应声明订阅，并将运行配置中的来源设为 `worldstate`；验收还要检查实际消息的 `source` 和 `schema`。

输出仅含 JSON 和图片引用，单次发布上限 256 KiB。超限或发布失败可从 `get_status()` 的 `publication_error` 查看。TopicBus 保留自身最近 50 条历史；插件缓存仍是每源一帧。控制端不得从 TopicBus 重新灌入私有或全局观测库。

运行时必须为 `running`。重启服务后检查状态；若为 `idle`，通过带管理员认证的 `/api/runtime/start` 启动，再等待实际新帧。不要把 HTTP 成功或插件显示 enabled 当作数据通过。

## 限时验收记录

`acceptance_recording` 默认关闭。临时开启后，在已安装插件的 `acceptance/events.jsonl` 保存 D04 读取结果及同轮快照，最长 180 秒、最多 32 MiB，不保存图像或凭据。验收后关闭该选项。临时 `worldstate_probe` 只检查 TopicBus，不作为控制路径，结束后停用并卸载。
