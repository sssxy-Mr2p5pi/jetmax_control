# JetMax YOLO 分割权重

本分支独立保存三个模型，配套 [JetMax Control 98aeb87](https://github.com/sssxy-Mr2p5pi/jetmax_control/tree/98aeb879d083a588ac5e45299571be8af270a6f5) 和 [AstrbotEX c5bdd9b](https://github.com/sssxy-Mr2p5pi/AstrbotEX/tree/c5bdd9b15e473d448f95ac2b1fd13f3141237c7f)。

| 文件 | 用途 |
|---|---|
| [yolov8n-seg.pt](weights/yolov8n-seg.pt) | 通用实例分割 |
| [office-5cls.pt](weights/office-5cls.pt) | Office 五类物品分割 |
| [best.pt](weights/best.pt) | 左右夹指分割 |

## 下载与校验

```bash
git clone --depth 1 --single-branch --branch codex/yolo-weights https://github.com/sssxy-Mr2p5pi/jetmax_control.git jetmax-weights
(cd jetmax-weights && sha256sum -c SHA256SUMS)
```

在控制代码的 real/fixed-wrist 分支下，把下载目录中的 weights 子目录传给打包脚本。例如，两个仓库目录并列时运行以下命令。

```bash
python3 scripts/package_vision.py --weights ../jetmax-weights/weights --out dist
```

EX 板载打包入口也使用同一个 weights 目录。模型元数据标注 AGPL-3.0，见 [Ultralytics 许可证](ULTRALYTICS_LICENSE.txt)。
