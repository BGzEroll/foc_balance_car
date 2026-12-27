#!/usr/bin/env bash
# 在 WSL 的本轮目录运行。输入为 r15.json、policy731.npy、policy555.npy 及拟合后的 fitted.xml。
set -euo pipefail
seed=$1
rounds=$2
shift 2
if [ "$seed" = 555 ]; then cp policy731.npy seed.npy; fi
if [ "$seed" = 601 ]; then cp policy555.npy fast.npy; fi
exec systemd-run --user --scope -q -p CPUQuota=105% -p MemoryMax=4G nice -n 14 \
    env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 DUTY=.165 \
    "${PYTHON:-python3}" -u warp_train.py "$seed" "$rounds" "$@"
