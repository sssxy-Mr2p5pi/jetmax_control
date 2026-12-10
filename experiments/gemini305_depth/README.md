# Gemini 305 真机深度与点云

JetMax 通过 Orbbec SDK 的 V4L2 后端读取 Gemini 305 的原生 Y16 深度流。每帧独立读取比例与该深度流的出厂内参。算法只使用深度。相机通过 USB 接通即可运行。

## 打开工作站预览

在图形桌面的终端运行下列命令。JetMax 上须有一个运行中的深度发布器。关闭 RViz 窗口会同时关闭本地 SSH 转发。

```bash
cd /home/sssxy/Projects/JetMax_Control_Worktree/experiments/gemini305_depth
./view.sh jetmax /home/jetmax/gemini305-depth-20261201-P5kVCH/live.sh
```

本次验收已打开 `jetmax-gemini305-rviz-preview.service`。可用 `systemctl --user is-active jetmax-gemini305-rviz-preview.service` 查看状态，用 `systemctl --user stop jetmax-gemini305-rviz-preview.service` 关闭此预览。

RViz 的左窗显示米制光轴深度，右窗支持旋转点云。固定帧为 `gemini305_depth_optical_frame`。`DELAYED` 表示从采样到当前已超过 4 秒，`STALE` 表示超过 4 秒没有收到新帧或仍在等待首帧。`DEPTH_ONLY` 表示只收到米制图。

## 启动 JetMax 采集

需要另起采集时，先结束原采集进程，在 JetMax 终端执行下列命令。输出样本目录必须是新目录。程序通过 USB 产品标识、序列号和深度流发现设备，可跨 `/dev/video*` 编号变化重新打开相机。

```bash
cd /home/jetmax/gemini305-depth-20261201-P5kVCH
export GEMINI_SDK_PATH=/home/jetmax/astrex/deployment-evidence/gemini305-sdk-20261201-yt8Ebq/sdk
export GEMINI_PYTHON=/home/jetmax/astrex/vision/yolo11n/.venv/bin/python
./live.sh --serial CV2TC510009H --sample "sample-$(date +%Y%m%dT%H%M%S)"
```

默认以 640×480、10 Hz 打开相机，Humble 发布上限为 3 Hz，可用 `--publish-hz` 调整。`--sample` 保存一帧原始 Z16、对应深度与点云、设备信息、时间戳、帧号及 SDK 对照值。后续帧继续发布。

## ROS 接口

JetMax 在 Humble 域 0 的本机回环发布。工作站通过 SSH 启动远端只读订阅器，在本机 Jazzy 域 72 重新发布同一帧。Isaac 使用独立域 71。

| `/jetmax_real/gemini305/depth/` 下的话题 | 类型 | 内容 |
|---|---|---|
| `image_m` | `sensor_msgs/Image` | `32FC1` 米制光轴深度，保留工作范围外的有效测量 |
| `camera_info` | `sensor_msgs/CameraInfo` | 本帧深度相机的分辨率、内参和畸变 |
| `points` | `sensor_msgs/PointCloud2` | 与深度图同分辨率的 XYZ，右、下、前为正，单位米 |
| `status` | `std_msgs/String` | JetMax 记录采集状态，工作站记录接收状态和帧龄 |

前三条消息共用帧名与 SDK 系统采样时间。米值等于 Z16 乘以该帧的 mm/count，再除以 1000。零值与饱和值 65535 产生 `NaN`。落在 0.04–1.00 m 闭区间的有效深度参与反投影，范围外的 XYZ 为 `NaN`。缺内参时仍输出米制深度。缺少帧比例时可查看原始 PNG。

在工作站独立订阅 10 组同帧消息，并核实 RViz 图像及点云订阅，可以运行

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
cd /home/sssxy/Projects/JetMax_Control_Worktree/experiments/gemini305_depth
/usr/bin/python3 verify_live.py /tmp/gemini305-live.json --count 10 --timeout 180 --require-rviz
```

## 回放保存的深度帧

从本目录运行。两个示例各用一个新输出目录。没有帧级哈希的历史元数据只用于原始帧回放。有哈希的元数据必须与输入像素匹配。

```bash
run_dir=../runs/20261201-gemini305-depth
/usr/bin/python3 geometry.py "$run_dir/historical/03_depth_raw.png" /tmp/gemini305-old-replay
/usr/bin/python3 geometry.py "$run_dir/measured/depth16.png" /tmp/gemini305-metric-replay --metadata "$run_dir/device-capture.json"
```

`depth_m.npy` 和 `xyz_optical_m.npy` 保留原生像素布局，可按 `[v,u]` 读取。`working_mask.png` 中白色表示工作范围内的像素。`points.ply` 只保存具有有效 XYZ 的点。SDK 采集器 `source.py`、几何计算 `geometry.py`、ROS 发布 `camera.py` 和 SSH 转发 `relay.py` 可分别检查。 [真机验收报告](../runs/20261201-gemini305-depth/ACCEPTANCE.md)
