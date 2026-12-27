#!/bin/bash
set -eu
export T=$PWD OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LD_LIBRARY_PATH=$PWD/../rl200
exec 9>../full/.gpu.lock
flock 9
while read -ra job;do
    systemd-run --user --scope -q -p MemoryMax=6000M bash -c '
        g=/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)
        env/bin/python -u ppo.py "$@"
        ret=$?
        cat "$g"/memory.{peak,events}
        exit "$ret"
    ' _ "${job[@]}" >"${job[0]}.log" 2>&1
done < "$1"
