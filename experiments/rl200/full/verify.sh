#!/usr/bin/env bash
# 从独立输出目录复算，不写入基线目录。
set -eu
D=$(cd "$(dirname "$0")" && pwd)
E=$(dirname "$D")
export T=${T:?use a new absolute output folder}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH="$D:$E"
mkdir -p "$T"
cd "$T"
python "$E/build.py" "$T"
python "$D/check.py"
python "$D/suite.py" fit2 policy555 lqi
python "$D/parity.py"
python "$D/board.py" "$T/lab" policy555 fit2 fit1 p64_1 p128_1
