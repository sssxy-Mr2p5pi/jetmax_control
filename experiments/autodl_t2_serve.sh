#!/usr/bin/env bash
set -euo pipefail
cd "${JETMAX_T2_DIR:-/root/autodl-tmp/jetmax-t2}"
unset http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
export NO_PROXY='*' no_proxy='*'
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 VLLM_NO_USAGE_STATS=1 DO_NOT_TRACK=1
export HF_HOME="$PWD/cache/hf" XDG_CACHE_HOME="$PWD/cache" VLLM_USE_FLASHINFER_SAMPLER=0
exec env/bin/vllm serve "$PWD/model" \
  --served-model-name Qwen/Qwen3-VL-8B-Instruct \
  --host 127.0.0.1 --port 8000 --dtype bfloat16 \
  --max-model-len 8192 --max-num-seqs 2 --gpu-memory-utilization 0.85 \
  --limit-mm-per-prompt '{"image":1,"video":0}' --enforce-eager
