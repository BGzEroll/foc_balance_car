#!/usr/bin/env bash
set -euo pipefail

case "$(uname -r)" in
    *microsoft*|*Microsoft*) ;;
    *) echo "This launcher runs only on WSL." >&2; exit 1 ;;
esac

here=$(cd -- "$(dirname -- "$0")" && pwd)
repo=$(cd -- "$here/../.." && pwd)
out="$here/runs"
runner=${1:-}
if [ "$#" -gt 0 ]; then shift; fi
light=false
case "$runner" in
    population) script=population.py; cap=(--device cuda --population 64 --elite 10 --trials 6 --out "$out");;
    ppo) script=ppo_v3.py; cap=(--device cuda --n 512 --horizon 96 --validate-worlds 64 --minibatch 4096 --out "$out");;
    sac) script=sac_v3.py; cap=(--device cuda --n 256 --minibatch 768 --replay 320000 --out "$out");;
    evaluate) script=evaluate_v3.py; cap=(--out "$out/eval"); light=true;;
    benchmark) script=benchmark_v3.py; cap=(--sizes 192 384 640 --ticks 400);;
    parity) script=parity_v3.py; cap=();;
    export) script=export_v3.py; cap=(); light=true;;
    analyze) script=analyze.py; cap=(); light=true;;
    lineage) script=lineage.py; cap=(); light=true;;
    tests) script=test_math.py; cap=(); light=true;;
    render) script=render_v3.py; cap=();;
    *) echo "Usage: $0 {population|ppo|sac|evaluate|benchmark|parity|export|analyze|lineage|tests|render} [arguments]" >&2; exit 2;;
esac

runtime="${XDG_RUNTIME_DIR:-/run/user/$UID}"
slice=focbalance-v3.slice
mkdir -p "$runtime/systemd/user"
unit=$(mktemp "$runtime/foc-v3-slice.XXXXXX")
cat > "$unit" <<'SLICE'
[Slice]
CPUQuota=700%
MemoryHigh=7G
MemoryMax=8G
MemorySwapMax=512M
TasksMax=144
SLICE
if cmp -s "$unit" "$runtime/systemd/user/$slice"; then
    rm "$unit"
else
    mv "$unit" "$runtime/systemd/user/$slice"
    systemctl --user daemon-reload
fi

# A currently running first-generation limited job occupies one slot during migration.
exec 8>"$runtime/foc-balance-v3-$UID.lock"
slots=(2)
if flock -n 8; then
    slots=(1 2)
    flock -u 8
fi
cpu_quota=325%
memory_high=3G
memory_max=4G
tasks_max=72
if $light; then
    available=$(awk '/MemAvailable:/ {print $2}' /proc/meminfo)
    current=$(systemctl --user show "$slice" -p MemoryCurrent --value)
    if [[ "$available" -ge 6291456 && "$current" =~ ^[0-9]+$ && "$current" -lt 5905580032 ]]; then
        slots=(3 "${slots[@]}")
    fi
    cpu_quota=150%
    memory_high=1G
    memory_max=2G
    tasks_max=32
fi
chosen=
for slot in "${slots[@]}"; do
    exec 9>"$runtime/foc-balance-v3-$UID-$slot.lock"
    if flock -n 9; then chosen=$slot; break; fi
done
[ -n "$chosen" ] || { echo "No available WSL experiment slot." >&2; exit 75; }

systemd-run --user --scope --quiet --collect --slice="$slice" \
    --unit="foc-balance-v3-$runner-$$" \
    -p CPUQuota="$cpu_quota" -p MemoryHigh="$memory_high" -p MemoryMax="$memory_max" \
    -p MemorySwapMax=256M -p TasksMax="$tasks_max" \
    env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
    FOCBAL_MODEL="${FOCBAL_MODEL:-$repo/balance_car.xml}" \
    FOCBAL_CUDA_MEMORY_FRACTION=.18 FOCBAL_GPU_DUTY=.67 \
    LD_LIBRARY_PATH="/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
    nice -n 6 "${FOCBAL_PYTHON:-$repo/../sky616-rl2/env/bin/python}" -u "$here/$script" "$@" "${cap[@]}"
