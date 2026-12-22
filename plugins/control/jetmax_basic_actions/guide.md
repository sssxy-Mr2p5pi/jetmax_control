# JetMax 基础动作

`jetmax_joint` 直接提供四路关节反馈。基础动作插件读取采集进程写出的 Gemini 观测。控制不需要 WorldState 插件。可在 EX 订阅 `plugin:jetmax_basic_actions:targets` 和 `plugin:jetmax_basic_actions:fingers`。

EX 保留动作权限、取消、账本和分段授权。设备插件检查配置、当前姿态、曝光、分段回执和停稳反馈。观察模式禁止抓取。夹爪只有写入回执，无法证明持物成功。
