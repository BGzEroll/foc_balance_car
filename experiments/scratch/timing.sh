#!/bin/bash
set -eo pipefail
mkdir -p "$T/sealed"
git -C "$R" archive 8957eff -- firmware/main experiments/rl200 simulation/mujoco/balance_car.xml |tar xf - -C "$T/sealed"
python "$T/sealed/experiments/rl200/build.py" "$T/before"
python "$E/build.py" "$T/after"
for branch in before after; do T="$T/$branch" python -c "from sim import calibrated;calibrated()";done
for name in lqi policy555 fit2 fp2 cem1 nom1 fit0 fit1 fast1 scale1end scale2end anti1 anti1more anti2 limit shift1 shift2 shift2more continued; do
    for d in before after; do echo "$d $name"; done
done | xargs -P5 -n2 bash -c 'export T="$T/$1"; nice -n 12 python switch.py "$1" "$2"' _
