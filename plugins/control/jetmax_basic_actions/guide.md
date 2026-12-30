# JetMax 动作、指令与授权

本插件向外部 EX 注册 `jetmax` 控制扩展。[动作与技能目录](resources/)提供名称、参数、端口、资源与成功策略。[语言模块](language/)负责指令理解、模型请求、绑定、目标复核与效果证据。[运动模块](motion/)提供运动学、轨迹、固定腕抓放与段间检查。

| 接口 | 作用 |
| --- | --- |
| `catalog.get`、`skill.get` | 读取当前动作目录、版本和技能 |
| `execution.submit`、`execution.get` | 传入原文步骤和版本，按执行引用查询进度、观测与证据 |
| `execution.help_reply`、`execution.assess` | 回复澄清请求，按终态事件和证据判断结果 |
| `execution.cancel` | 向当前执行请求取消，等待驱动与账本确认 |

[适配器](adapter.py)校验请求身份和字段。上层通用会话、账本和调度由 EX 提供。每个分段需当前父命令授权及有效期限。失效的端口、目标或授权不能沿用。插件停用时释放扩展，新会话的四轴权限重新锁定。

在 [dashboard.html](dashboard.html) 中查看设备授权状态。管理接口为 `/api/v1/ex/extensions/jetmax/joints`，变更需管理员身份、当前修订号和设备就绪状态。界面解锁不能覆盖驱动限制。缺少停稳证据时保留资源锁，不能自动重试。
