# JetMax YOLO 分割权重

[JetMax Control](https://github.com/sssxy-Mr2p5pi/jetmax_control/tree/codex/jetmax-control-split-20261222) 的两个插件各自只使用一份权重。

| 文件 | 插件 | 用途 |
|---|---|---|
| [yolov8n-seg.pt](weights/yolov8n-seg.pt) | `yolo` | 通用物体实例分割 |
| [best.pt](weights/best.pt) | `jetmax_gripper_yolo` | 左右夹指分割 |

在控制仓库根目录下载权重并校验。两个 ZIP 可独立安装。

```bash
git clone --depth 1 --single-branch --branch codex/yolo-weights https://github.com/sssxy-Mr2p5pi/jetmax_control.git ../jetmax-weights
(cd ../jetmax-weights && sha256sum -c SHA256SUMS)
python3 scripts/package_vision.py --weights ../jetmax-weights/weights --out dist
```

板载采集和工作站也使用这个权重目录。模型元数据标注 AGPL-3.0，见 [Ultralytics 许可证](ULTRALYTICS_LICENSE.txt)。旧版交付如需复现，请取原提交 `d086d6d`。
