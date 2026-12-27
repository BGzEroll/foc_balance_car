#!/bin/bash
set -eu
exec 9> ../full/.gpu.lock
flock 9
systemd-run --user --scope -q -p MemoryMax="$RAM" nice -n 10 bash -c '
g=/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 env/bin/python -u cuda_ppo.py "$@"
status=$?
cat "$g"/memory.{peak,events,pressure}
exit "$status"
' _ "$@"
