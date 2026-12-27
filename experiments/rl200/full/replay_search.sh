#!/usr/bin/env bash
# 保留原始 git 对象，重建旧评分与仅修正偏航列的对照。
set -eu
D=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$D" rev-parse --show-toplevel)
out=${T:?use a new directory}
mkdir -p "$out/sealed"
git -C "$root" archive 63c3d69 -- firmware/main experiments/rl200 simulation/mujoco/balance_car.xml | tar -xf - -C "$out/sealed"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for name in legacy patched; do
    export T="$out/$name"
    cp -r "$out/sealed/experiments/rl200" "$T"
    python "$out/sealed/experiments/rl200/build.py" "$T"
    cd "$T"
    export PYTHONPATH="$T"
    if [ "$name" = patched ]; then
        sed -i 's/18 + j/18 + 2 * j/' scale.py
    else
        python blind.py lqi policy555
    fi
    python -c 'import scale;scale.optimize(731)' > training.log
done
T="$out/legacy" PYTHONPATH="$out/legacy" python "$D/yaw.py" > "$out/yaw.csv"
diff "$D/yaw.csv" "$out/yaw.csv"
