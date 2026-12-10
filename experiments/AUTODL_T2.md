# 在 AutoDL RTX 5090 复跑 JetMax T2

Nano 向硅基流动 B1 和自托管服务 B2 发送同一模型名 `Qwen/Qwen3-VL-8B-Instruct`。实验读取相机 2 的两张归档 JPEG，保留拍摄时的字节、机位和时间。记录的是模型填参和图像判断，ROS Goal 次数为零。[11 月 27 日实测结果](runs/20261126T171733Z-autodl5090-t2/REPORT.md)

## 在云实例上启动服务

这台机器的系统 Conda 环境是 `/root/miniconda3/envs/torch_env`。Python 3.11.15、PyTorch 2.9.0+cu128 和 RTX 5090 的 CUDA 张量计算已通过检查。驱动为 595.71.05，系统 `nvcc` 为 11.8，PyTorch 构建对应 CUDA 12.8。实验环境位于数据盘，共用现有 PyTorch，单独提供匹配的 torchaudio 2.9.0 和推理服务依赖。

在云实例中检查服务或从已经部署好的数据盘启动它。

```bash
cd /root/autodl-tmp/jetmax-t2
curl -q --noproxy '*' -fsS http://127.0.0.1:8000/v1/models
```

服务停止后，在同一目录运行下面一行，并等待模型列表出现完整的模型名。

```bash
nohup bash serve.sh </dev/null > vllm.log 2>&1 &
```

本次权重取自国内 ModelScope。清单 `model-manifest.json` 包含每个文件的大小和 SHA256。推理进程使用本地权重和 BF16，服务监听云实例的 `127.0.0.1:8000`。模型名、数据类型、上下文长度及批处理参数见启动脚本。[ModelScope 模型](https://modelscope.cn/models/Qwen/Qwen3-VL-8B-Instruct)

## 同款新实例的首次部署

以下命令适用于已核实的 torch_env 镜像。在新实例上先运行小张量检查，输出应显示 RTX 5090、PyTorch 2.9.0+cu128 和数值 140。现有实例直接使用上面的启动命令。

```bash
P=/root/miniconda3/envs/torch_env/bin/python
"$P" -c 'import torch; x=torch.arange(8,device="cuda"); print(torch.cuda.get_device_name(),torch.__version__,(x*x).sum().item())'
mkdir -p /root/autodl-tmp/jetmax-t2
cd /root/autodl-tmp/jetmax-t2
unset http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY PIP_PROXY PIP_EXTRA_INDEX_URL
export NO_PROXY='*' no_proxy='*' PIP_CONFIG_FILE=/dev/null
export PIP_INDEX_URL=https://pypi.tuna.tsinghua.edu.cn/simple
"$P" -m venv --system-site-packages env
printf '%s\n' 'torch==2.9.0+cu128' 'torchvision==0.24.0+cu128' 'torchaudio==2.9.0' > runtime-constraints.txt
"$P" -m pip --python "$PWD/env/bin/python" install --timeout 120 --resume-retries 6 \
  -c runtime-constraints.txt 'vllm==0.12.0' 'transformers==4.57.3' 'torchaudio==2.9.0'
/root/miniconda3/envs/torch_env/bin/modelscope download Qwen/Qwen3-VL-8B-Instruct \
  --local-dir "$PWD/model" --max-workers 8
```

将工作树中的启动脚本传到实例数据盘，命名为 `serve.sh`。将本次结果目录中的 `model.sha256` 也复制到 `/root/autodl-tmp/jetmax-t2/`。在模型目录运行 `sha256sum -c ../model.sha256`，然后回到上一级启动服务。[启动脚本](autodl_t2_serve.sh)

## 在 Nano 上连接

在电脑运行 `ssh jetmax` 后，终端提示符应为 `jetmax@astrex`。以下命令在 Nano 上运行。在 Nano 的 SSH 配置中为当前实例设置 jetmax-model 别名、端口和认证方式。

```bash
ssh -S ~/.ssh/jetmax-model.ctl -O check jetmax-model
curl -q --noproxy '*' -fsS http://127.0.0.1:18000/v1/models
```

如果控制连接已结束，在 Nano 上重新建立它。

```bash
ssh -M -S ~/.ssh/jetmax-model.ctl -fNT \
  -o IdentitiesOnly=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=20 \
  -L 127.0.0.1:18000:127.0.0.1:8000 jetmax-model
```

## 检查或运行对照

本次 Nano 已有完整测试目录。在新目录重建相同的运行器时，可使用报告目录内的 `nano-replay.tar.gz`。该包的 SHA256 为 `581e0214669585411fc13063bddc21f28a06f728383bd6d30aba49fa42e73724`，包含此次 EX 源码、插件、运行器和两张固定 JPEG。在 Nano 的空目录解包后，从解包目录设置下方的 `PYTHONPATH`。以下命令使用这台 Nano 已装 Pillow 的 Python。

```bash
cd ~/astrex/deployments/t2-fixed-581e02146695
export PYTHONPATH="$PWD/ex:$PWD"
PY="$HOME/astrex/vision/yolo11n/.venv/bin/python"
"$PY" -m unittest experiments.test_t2_replay
"$PY" experiments/t2_replay.py
```

新启动的推理服务可能先显示模型名，首次生成仍需构建计算缓存。本次初次预热中，B2 两种输入均超过了原定的 20 秒时限。需要单独检查 B2 时，在 Nano 的同一终端执行以下命令，每种输入调用一次。两条都返回动作后，再启动 B1/B2 配对。

```bash
"$PY" - <<'PY'
from experiments import t2_replay as t

backend = t.model_backend('B2')
provider = t.JointPrimitiveProvider(None, {})
refs = t.load_refs(t.ARCHIVE)
try:
    for phase, group, mode, case in t.schedule():
        if phase != 'warmup':
            break
        if group == 'B2':
            row = t.trial(backend, provider, refs, 'diagnostic', group, mode, case)
            print(mode, round(row['elapsed_ms']), 'ms', row.get('error', 'ok'))
            if not row['action_correct']:
                raise SystemExit(1)
finally:
    backend.close()
PY
```

运行正式请求时，先通过现有凭据入口提供 B1 密钥。也可在当前终端用 `read -rs` 隐藏输入。

```bash
unset http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
export NO_PROXY='*' no_proxy='*'
read -rs -p '硅基流动 API Key：' B1_API_KEY
export B1_API_KEY
echo
"$PY" experiments/t2_replay.py --run --output "experiments/runs/t2-$(date -u +%Y%m%dT%H%M%SZ)"
unset B1_API_KEY
```

每个机位有五条 45°／75°交替指令。两家服务各收十次纯文本、十次图文请求。两组均使用 EX 的提示词、动作目录、`json_object` 和温度 0。每种输入各有五对由 B1 先发。各服务复用自己的 HTTP 连接，首次文本和首次图文另记为预热。

`trials.jsonl` 保存期望动作、模型原始 JSON、关节参数、图像哈希、连接耗时、请求字节数、端到端耗时及错误。`summary.json` 汇总 40 条正式样本，并单列 4 条预热。延迟基于拿到可解析模型 JSON 的样本。P95 取最近秩，每组十条时对应组内最大值。配对差值只使用两端均有结果的同一题。

两个机位各一张图。拍摄时操作者确认夹爪空载。依据原图预标注，机位 1 两指分离、间隙清楚。机位 2 指尖被画框裁切，完整开合和指间物体记为未知。重复结果可用于比较固定画面的识别一致性。新画面、闭合姿态和夹物姿态需要另行采样。
