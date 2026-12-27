#!/usr/bin/env bash
# 在实际归档根目录生成本机索引。只处理本轮数据。
set -eu
cd "${T:?set T to the archive root}"
cat > INDEX.md <<'TXT'
# 200 Hz 全参数实验本机索引

- first/live 包含连续观察结束时的 555 原始流。batch1 和 batch2 分别是初次与续训后部署，live 目录有 events.log 和 data.bin。批次目录下含串口校验向量、固件、ELF、MAP 和烧录日志。
- restored.log、restore.flash 对应最终默认版本，正式镜像在 ../rl200/fixed。测试版的地址由各自 flash_args 给出。不要重放现场串口调位指令。
- legacy、patched 为原始与修正偏航列的同预算复算。repro 是从封存 Git 对象的独立复算。fresh 和 finalcheck 是当前主机端验收副本。
- jobs.txt 所列名称对应各自同名目录。params.json 是配置，domain.npz 是第一批物理参数和指令，gNNN.npy 为中心，best.npy 为验证最优，latest.pkl 为可信本地中断恢复用的分布或优化器状态。文件根目录有相应日志。只从本机可信归档加载 Python 检查点。
- gpu1451 包含 Warp 各代选择和最新分布，initial.time、audit.time、1451.time 为工作区间。open.npz 和 closed.npz 为开环与闭环 GPU 逐拍记录。
- hold_*.csv 为独立验收，hold_*.npz 保留首种子和未跑满轨迹。stop_*.csv 为制动窗口。split_*.csv 为因素拆分。post_*.csv 为针对失败后的新种子。fit.csv 为 405 组拟合结果。
- SHA256SUMS 覆盖日志、表格、网络、搜索状态、测量文件和镜像。用 sha256sum -c --quiet SHA256SUMS 核验。
TXT
find . -maxdepth 3 -type f \( -name '*.npy' -o -name '*.npz' -o -name '*.time' -o -name '*.bin' -o -name '*.elf' -o -name '*.map' -o -name '*.csv' -o -name '*.pkl' -o -name '*.log' -o -name '*.flash' -o -name 'params.json' \) -print0 |sort -z|xargs -0 sha256sum > SHA256SUMS
