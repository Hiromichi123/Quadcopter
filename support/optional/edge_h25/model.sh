#!/bin/bash
set -eu
cd "$HOME/quad-edge"
export PATH=/usr/local/cuda/bin:$PATH
export LD_LIBRARY_PATH=/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}
case "${1:-8b}" in
    8b) base=Qwen3VL-8B-Instruct; quant=Q8_0 ;;
    30b) base=Qwen3VL-30B-A3B-Instruct; quant=Q4_K_M; export LLAMA_ARG_CACHE_RAM=0 ;;
    *) echo "Usage: $0 [8b|30b]" >&2; exit 2 ;;
esac
model="models/$base-$quant.gguf"
vision="models/mmproj-$base-F16.gguf"
[[ -s "$model" && -s "$vision" ]] || { echo "Missing weights for $base" >&2; exit 1; }
exec ./cuda/bin/llama-server -m "$model" \
    --mmproj "$vision" --host 127.0.0.1 --port 18080 \
    --alias local -ngl 99 -c 8192 -np 1 -b 512 -ub 256 -t 4 --jinja --no-webui
