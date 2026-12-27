#!/usr/bin/env bash
# 读取同一份搜索清单，在独立工作区重建。先运行 verify.sh。使用包含 CPU PyTorch 的 Python。
set -euo pipefail
D=$(cd "$(dirname "$0")" && pwd)
export PYTHONPATH="$D:$(dirname "$D")" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
while read -r name args; do
    if [[ -n "${ONLY:-}" && ! "$name" =~ $ONLY ]]; then continue; fi
    case "$name" in
        *end) parent=${name%end};;
        *more) parent=${name%more};;
        limit) parent=anti1more;;
        continued) parent=fit2;;
        *) parent="";;
    esac
    if [ -n "$parent" ]; then cp -r "$T/$parent" "$T/$name"; fi
    python -u "$D/train.py" "$name" $args | tee "$T/$name.log"
done < "$D/jobs.txt"
