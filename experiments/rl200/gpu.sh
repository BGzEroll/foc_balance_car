#!/usr/bin/env bash
# WSL 同一目录共用锁，GPU 作业串行。内存预算由现场可用量给出。
set -euo pipefail
exec 9> .gpu.lock
flock 9
systemd-run --user --scope -q -p MemoryMax="${RAM:?set RAM from host memory}" nice -n 14 bash -c '
  group=/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)
  env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 DUTY=.155 "${PYTHON:-python3}" -u warp_train.py "$@"
  status=$?
  cat "$group"/memory.{peak,events,pressure}
  exit "$status"
' _ "$@"
