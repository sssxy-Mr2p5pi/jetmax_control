# AstrBot 的 JetMax 关节指令

在 AstrBot 安装 `scripts/package_upper.py` 生成的 `astrbot_plugin_jetmax_tools.zip`。管理员发送 `/jetmax 将夹爪闭合到75度` 时，插件通过 A.E.B 转发原文，EX 使用已配置的 Qwen 绑定参数。同一会话内同一消息 ID 对应同一批次。

发送 `/jetmax 看图 将夹爪闭合到75度` 时，EX 从 worldstate 读取本次相机 JPEG，并把图像和指令放入同一次模型请求。缺少有效图像时，绑定失败并保留原因。配置 EX 模型为总是使用图像时，普通指令也会读取图像。

`received` 或 `injected` 表示 EX 已接收这条消息。通过 `upper.primitives.get` 按批次查询后续动作状态。夹爪成功写入 PWM 后，实际开度仍需现场或独立观测确认。

## 历史上层模型对照

在候选 AstrBot 已配置聊天模型后，管理员可在要测的会话里发送 `/jetmax_model_session 开启`。这会在 AstrBot 用户的私有目录创建同机 Unix socket，供实验脚本仅请求模型输出。运行器使用 `--upper-generator scripts.astrbot_trial_client:generate`，会单独记录模型耗时和同机调用总耗时。上层密钥仍由 AstrBot 读取。实验结束发 `/jetmax_model_session 关闭`。该接口默认关闭，开启它本身不会向 ROS 下发动作。候选 AstrBot 和运行器须使用同一系统用户；如需指定 socket，两个进程可设置相同的 `JETMAX_TRIAL_SOCKET`，父目录由该用户持有且权限为 `0700`。
