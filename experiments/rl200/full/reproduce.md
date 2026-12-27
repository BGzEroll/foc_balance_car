# 独立复算与部署索引

## 复算主结果

仓库根目录，Linux、Python 3.13、g++、clang-format、Git。T 是空的绝对路径，与本地历史记录分开。NumPy、MuJoCo 3.16.0 用于 CPU 验收。全参数 PPO 使用 PyTorch 2.9.1+cpu。绘图使用 Matplotlib 和 Noto Sans CJK SC。

```bash
export ROOT=$PWD E=$PWD/experiments/rl200 D=$PWD/experiments/rl200/full
export T=$(mktemp -d)
export PYTHONPATH="$D:$E" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -m venv "$T/venv"
source "$T/venv/bin/activate"
python -m pip install numpy mujoco==3.16.0 matplotlib pyserial
(cd "$D" && sha256sum -c weights.sha256)
bash "$D/verify.sh"
cd "$T"
python "$D/suite.py" cem1 nom1 fit1 fit0 scale1end scale2end fast1 fp2
python "$D/split.py" lqi policy555 fit2
python "$D/extra.py" lqi policy555 fit2 anti1 anti2 anti1more limit shift1 shift2 shift2more continued
cp "$D"/{road.csv,brake.csv,road.npz} .
python "$D/stats.py"
python "$D/compare_runs.py"
```

counts.csv 由 evidence.py 根据完整本地记录生成。仅有仓库时直接使用下列命令比较独立生成的统计表。已在本机空输出目录复算 Fit2、555、LQI 各 216 条和停车序列，三份 hold 与 stop 表均逐字节一致，导出实验副本的 main 目录也一致。不同平台的浮点误差可能改变接触事件。

```bash
diff "$D/totals.csv" totals.csv
diff "$D/cases.csv" cases.csv
diff "$D/road_matched.csv" road_matched.csv
cp "$D"/{curves.csv,traces.npz} .
python "$D/figures.py"
```

重现旧模型与修正偏航列的同预算训练需要本地有 63c3d69 对象。以下流程已独立验证，两个版本同种子分别训练到 21 代，yaw.csv 和 regression.csv 都与封存结果一致。R15 的来源与原文件校验见[上轮归档说明](../reproduce.md)。

```bash
cd "$ROOT"
export T=$(mktemp -d)
bash "$D/replay_search.sh"
python "$E/build.py" "$T"
cd "$T"
python "$D/regression.py"
diff "$D/regression.csv" regression.csv
```

## 训练

[完整 CPU 命令清单](jobs.txt)每行传给 train.py，T 目录保存检查点及实际域样本。先在独立目录执行 verify.sh，再在同一 Python 环境安装 CPU 版 PyTorch。下面第一条只复算实车链，第二条用于独立空目录内重建全部。不要在已有数据目录重复运行。选择器按名字优先取 T 内的训练结果，否则读随仓库发布的冻结权重。归档命名的末尾数字通常是实验编号，并非模型结构。

```bash
ONLY='^(cem1|fit2)$' bash "$D/reproduce_training.sh"
# 完整重建使用另一个已运行 verify.sh 的新目录
bash "$D/reproduce_training.sh"
cd "$T"
python "$D/changes.py"
python "$D/select_model.py" policy555 lqi cem1 cem2 scale1 scale2 nom1 nom2 p24_1 p24_2 p64_1 p64_2
python "$E/gate.py" fit1 fit2 fit0
python "$E/accept.py" fit1 fit2 fit0
```

首轮 CEM 与 PPO 的 24、64、128 宽度迁移均以 555 为父策略。训练种子看 jobs.txt。select_model.py 验证基种子 420034，运动及接触复核 47762–47765。训练内验证种子 87462、87210。上轮看过的 6153130 仅用于回归。新套件每工况六次，种子为 9557000 加工况下标乘 100 再加重复号。额外故障拆分从 811100 开始，延长训练后的再次验收从 414000 开始。三者分开统计。预先选定第二批 Fit2 实车主候选，后续专项没有回填盲测。

训练日志含有效步、槽位、验证分、最佳、累计秒和课程。续训时日志沿用检查点累计步数、时间、搜索分布和随机状态。中断时用原始命令加 --resume，保留同一目录。CPU 端只加载自己创建的 latest.pkl。每代 GPU 写 gNNN.npz 和原子更新的 latest.npz。训练代码和板端没有 LQI 动作标签。全参 CEM 直接采样所有隐藏层和输出矩阵，用成对正负采样、精英均值和衰减探索。PPO 有独立 Actor 与 Critic，仿真探索噪声在 tanh 之前。独立宽度实验以冻结向量验证扩宽函数，最差差值为 5.01 和 11.44 µA。

## WSL GPU

先运行 verify.sh 生成 fitted.xml、commands.npy、open.npy。将三文件和上级目录的 warp_train.py、gpu.sh、policy555.npy 复制到 WSL 同一独立目录。GPU 使用 5060 Ti 16 GB、PyTorch 2.10.0+cu130、warp-lang 1.20.1、MuJoCo / mujoco-warp 4.2.0，需用户 systemd 和 flock。复算前按宿主与 WSL 实际剩余内存重新确定 RAM。以下为本轮用量。

```bash
export PYTHON=$(command -v python)
RAM=1320M bash gpu.sh audit
RAM=1320M bash gpu.sh 1451 12
# 仅恢复已经中断的 1451 使用 RAM=1320M bash gpu.sh 1451 12 --resume
```

复制 open.npz、closed.npz 和 gpu1451 到 CPU 的 T 目录。执行 python "$D/parity.py" test 和 python "$E/choose.py" gpu1451。parity.txt 的 absmax 列为真俯仰、真速度、左实测电流、左扰动、位置参考、航向参考、左动作、全输入，contacts 为相邻物理时点接触总数不同的拍数，末尾为 CPU 与 Warp 的真速度 RMS。CPU 和 GPU 的驱动动态有独立实现。开环在真实越界处截断，两条大于可用长度的请求均显示实际共同长度 107。

[GPU 记录](gpu.txt) · [计时区间](timing.npz) · [统计](duty.txt)。主机同时运行游戏，WSL nvidia-smi pmon 未提供进程 SM 占比。所有 GPU 工作串行，脚本独占同一目录的锁，其他计算在开发机 CPU 上。用一个或两个 5 ms 物理周期对应的 CUDA Graph 为小批，等待同步后按 15.5% 工作时间目标休眠。duty.py 计算工作区间与 1、5、10 s 滚动窗的最大交集。两次核对与 1451 训练区间分别约 14.7%、14.6%、14.7%，三次测到的最大 1 s 窗为 17.40%，最大 5 s 窗 15.24%。计时包含 Python 与等待，初始化、CUDA 建图、少量代际读回不在这组计时内。最长单次同步区间约 166 ms，含重置和主机开销。没有硬件级进程隔离或整段每一瞬间低于 20% 的证据。

WSL 启动时约 14 GiB 可用、4 GiB 交换空闲、GPU 约 6.8 GiB 空闲，Windows 可用物理内存一度约 1.2 GiB。第一次核对 cgroup 峰值 1536 MiB 触及上限，收缩后复核及训练 1320 MiB，均触及内存回收，OOM 和 OOM kill 为零。Torch 报告的 8 MiB 不代表完整显存。一次远端完成后的连接退出，已单独取回全部 12 代、计时和最新分布。没有改动全局驱动、游戏或 WSL。

## 板端

所有实验只生成临时副本。CPU 生成的 lab 与 IDF 环境分开。用 ESP-IDF 6.1.1、240 MHz 双核，正式配置沿用上轮 555 所用 sdkconfig，复制后只改实验 UART。初始化会转轮，板端测试前先确认两机位、支撑姿态、供电与线缆。使用空目录，不把 lab 指向正式 firmware。

```bash
# CPU 的训练或复算环境，先构建 plant.so
cd "$ROOT"
python "$D/board.py" "$T/lab" policy555 fit2 fit1 p64_1 p128_1
# 第一批改为 policy555 cem1 nom1 p64_1 p128_1
cp firmware/sdkconfig "$T/board.cfg"
python "$E/baud.py" "$T/board.cfg"
# 激活 IDF 环境后
idf.py -C "$T/lab" -B "$T/build-lab" -D SDKCONFIG="$T/board.cfg" -D PROJECT_VER=full-batch2 build
cd "$T/build-lab"
esptool --chip esp32s3 -p "$PORT" -b 921600 --after no-reset write-flash @flash_args
# 使用含 pyserial 的解释器
python "$E/ground.py" balance_car.bin "$T/batch2/live"
```

若无本机 sdkconfig，先按上轮复现页的 fixed 构建生成 fixed.cfg 再复制。串口一行一命令，s 读状态，0/1/2 在待机时选网络，v 跑 96 条数值向量，h 在低优先级任务基准测试 64 和 128 宽度。r 为 LQI 起立并旁路，t 为站稳后独立接管，u 为从支撑第一拍独立输出。m、n、k 使用 MCU 的 1300 拍输入。l 触发 LB，x 调用原紧急退出，s 核对。quit 只关串口。测试后烧回默认版本。实体 Xbox 未连接，调位脚本不能用于无人自动起立。

## 记录布局与本地文件

- [fields.py](../fields.py) 中仿真轨迹共 33 列，前 24 列沿用上轮编号，19 是无偏真实姿态，24–25 是最近已执行子步的 DOB 后电流目标，26–32 是横滚读数、真实航向、起立失败、倾角退出、位置参考、航向参考、母线。电流数组对应采样时点，不能将同一行实测电流当作刚下发动作的响应。
- [实车数据](road.npz) 是含字段名的原始切片，键为批次、序列类型、起始 MCU 序号。rise 取从起立开始的 600 拍，其余为 m/n/k，位置为轮程。实车左右原始 q 轴转车体方向分别取反、同号。owner=0 为 LQI，1 为 LQI 起立后独占，2 为全程策略。没有把旁路动作写给电机。
- [模型轨迹](traces.npz) 含 LQI、555 和 Fit2 的长测、快速反拨、旧强切换、两侧起立行驶和 m 的首种子。其余逐项成绩见 cases.csv，积分指标为轨迹内累计再跨种子平均。fell 为提前终止且排除未起立和数值异常，存活但超出任务误差要求仍算未通过。扩展的正弦任务主要看相位和幅值，不以通用停车通过率判断带宽。
- 本地 local-artifacts/full/INDEX.md 与 SHA256SUMS 对应完整原始流、模型、运行日志、优化器和 ELF/MAP。令 T 指向该目录，在单独空目录运行 vehicle.py batch1、vehicle.py batch2、real.py、fit.py、fit.py batch1 batch2、stats.py、compare_runs.py、evidence.py、figures.py 可复算地面及模型表。模型校准选第一批首次 m，控制独立执行同指令，执行器单独取每 100 拍的 60 拍同请求窗，去掉每窗最初两拍。帧号、窗口与未通过记录均保留。
