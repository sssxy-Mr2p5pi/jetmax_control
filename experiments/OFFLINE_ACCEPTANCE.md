# 2026-11-25 离线验收

本轮在开发机 ROS 2 Jazzy 完成控制链路对照。上线前仍须在 Nano/Humble 使用当次真实模型和驱动复测。Nano 上读取了 AstrBot 的模型配置和面板监听状态，其正式服务继续使用原版本。

## 离线动作结果

| 项目 | A 上层结构化指令 | B1 硅基流动接口格式 | B2 自建接口格式 |
| --- | ---: | ---: | ---: |
| 用例通过 | 20/20 | 20/20 | 20/20 |
| 动作有效、提交后取得对应驱动状态 | 12/12 | 12/12 | 12/12 |
| 拒绝缺参、歧义、类型或越界错误，ROS 提交数为零 | 8/8 | 8/8 | 8/8 |
| EX 发起的本地测试模型请求数 | 0 | 20 | 20 |
| 所有有效动作，EX 收到结果至发 ROS 的中位数（ms） | 27.45 | 31.35 | 20.74 |
| 仅夹爪，EX 收到指令至匹配状态的中位数（ms，各 3 条） | 22.44 | 41.30 | 35.71 |
| 仅夹爪，ROS 提交至匹配状态的中位数（ms） | 7.89 | 8.57 | 8.38 |

合法指令覆盖四个关节的绝对目标和增量。每条动作有相同 Goal ID 和同一驱动会话的状态。A 的 20 条输入是预置的结构化输出，另用 AstrBot 工具入口测了明确指令与模糊指令。B1/B2 的 HTTP 接收方运行在本机。仅凭这些数值还无法比较 DeepSeek、硅基流动和自建模型的质量或云端耗时。三组的通用校验与账本提交中位数都超过了方案里的 20 ms 目标。[逐条请求](runs/20261125T142343818049Z-fake-fixture/trials.jsonl) · [分组评分](runs/20261125T142343818049Z-fake-fixture/acceptance-scores.json) · [上层工具到假驱动](runs/20261125T142546Z-astrbot-tool-fake-smoke/trials.jsonl)

## 控制链的改动

- **动作交付。** EX 接到已绑定的单步动作后，直接通过 ActionService 提交。上层结构化动作在 EX 内发起零次模型请求，B 路线发起一次。取消与动作租约继续生效。驱动在发布完成状态时附 Goal ID、会话和单调时钟打点。
- **动作收尾。** 臂体读取同一会话的有效位置并与目标窗口比对。夹爪核对 `command_written` 和实际写入的命令角度。位置回读、PWM 写入和人眼看到的闭合分别记录。共享通信故障或结果未明保留原有锁定语义。
- **调度与账本。** 移除了动作回调的 20 ms 硬上限。离线调试曾出现一次夹爪增量命令已提交、EX 却收尾为 `UNKNOWN`。保留了原始样本，并修复了持锁读取、账本重复查询和插件在空状态队列上忙等的问题。单独复测相同的六条假夹爪指令，EX 收到指令至状态确认的中位数从 475.1 ms 降到 32.9 ms。[原始失败批次](runs/20261125T141521750488Z-fake-fixture/trials.jsonl) · [修复前](runs/ex-primitive-profile-before.json) · [修复后](runs/ex-primitive-profile-paced.json)
- **持久化。** 工作站为每种 SQLite 设置建立 6 个新库，每库首条后再测 20 条。后续命令准入的中位数，DELETE+FULL 为 1.406 ms，WAL+FULL 为 0.800 ms，WAL+NORMAL 为 0.249 ms。候选采用 WAL+FULL，优先保证断电后已确认的动作 ID 可恢复。Nano 的 TF 卡刷盘耗时待测。[原始数据](runs/ledger-comparison.json)
- **硬件与传输。** 真驱动在打开会话时加载 SMBus 并打开 I²C 设备，实时 I/O 超时配置为 80 ms。HTTP 客户端复用连接，已经发出的不确定请求不自动重发。新鲜相机帧以观测 ID、源时间戳和 SHA256 与实际发送字节关联。已用合成的 640×480 JPEG 验证 HTTP 接收端确实收到相同字节。[图像接口记录](runs/model-schema-wire.log)

## 证据与待测项

| 证据 | 结果 |
| --- | --- |
| [EX 全套回归](runs/ex-post-siliconflow-full.log) | 1,247 项通过 |
| [JetMax 工作树回归](runs/worktree-final.log) | 201 项通过 |
| ROS 两包 | 开发机 Jazzy 已构建，colcon 报告 56 项通过 |
| [模型与供应商管理](runs/model-backend-regression.log) · [浏览器操作](runs/model-backend-dashboard/result.json) | 后端与管理 60 项、浏览器 7 项通过 |
| [A.E.B 实际协议](runs/upper-bridge.json) | 四份工具定义可用，重复消息只交付一次 |
| [独立提取后的候选包复测](runs/20261125T142547698016Z-candidate/extracted/experiments/runs/20261125T142612496236Z-fake-fixture/summary.json) | 新工作目录构建，并再次通过 60/60 离线对照 |
| [候选发布包](runs/20261125T142855471756Z-candidate/jetmax-control-candidate.tar.gz) · [SHA256](runs/20261125T142855471756Z-candidate/SHA256SUMS) | 最终包仅更新逐帧评分器，已在同一组结果上复算。其余运行文件逐项一致。[包间核对](runs/20261125T142855471756Z-candidate/release-check.json) |
| [迁移后的逐文件清单](runs/archive-SHA256SUMS) | 1,241 个历史文件。最终重查了文件数量、总字节数和原有夹爪动作校验清单 |

此页记录开发机离线基线。随后已完成两组真实模型和 Nano 夹爪对照，现场相机项目仍待测。[后续真机记录](runs/20261125T144427Z-nano-direct-ab/REPORT.md) 夹爪测试记录 PWM 角度，`profile` 仍待定。[当前实验入口与配置](README.md)
