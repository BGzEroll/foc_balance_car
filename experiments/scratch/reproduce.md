# 复验、训练与部署索引

## 纯离线复算

从仓库根目录开始。Linux、g++、clang-format、Python 3.13，CPU MuJoCo 3.16.0、NumPy 2.5.5、Matplotlib 3.11.2。用独立的绝对路径 T，避免覆盖实测记录。先看图表时只需 NumPy、Matplotlib 和中文字体。以下命令不打开串口。

```bash
export R="$PWD" S="$PWD/experiments/scratch" E="$PWD/experiments/rl200"
export D="$E/full" T=$(mktemp -d)
export PYTHONPATH="$S:$D:$E" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
cd "$S"
python -m venv "$T/env"
source "$T/env/bin/activate"
python -m pip install numpy==2.5.5 mujoco==3.16.0 matplotlib==3.11.2 pyserial
python tables.py
python compare_speed.py
python charts.py
python prepare.py
python build.py
python commands.py
python bench.py holdfinal
python verify.py
cut -d, -f1 results/sim.csv | tail -n +2 | grep -vx holdfinal | xargs -P4 -n1 python bench.py
python verify.py
printf '%s\n' holdfinal holdreset s3final first m1final lqi 555 fit2 | xargs -P4 -n1 python paired.py
python dynamic.py
printf '%s\n' lqi 555 fit2 fp2 first s3final holdfinal m1final | xargs -P4 -n1 python replay_old.py
bash timing.sh
python time_test.py
```

verify.py 对比生成列和 results 压缩表。在本机全量档案里另有 repro 子目录时直接对比两套目录，排除路径名变化并允许新增的频响交叉列。不同 CPU 或求解器版本可能改变接触时刻。timing.sh 从 Git 提取 8957eff，不改工作区，before 和 after 各跑 19 个模型。CPU 训练和冻结序列复核另需 PyTorch 2.9.1+cpu。安装后运行 `python test_sequence.py`。不需要 GPU 复算 CPU 成绩。

## 训练谱系

随机根在独立目录运行下列命令，初始文件校验见 [hashes.txt](results/hashes.txt)。prepare.py 可直接恢复同一随机根、热启动点、三个上车检查点和中间保留点，无需重训。仅用于复验时不要在装有原始档案的目录运行 prepare.py。

```bash
python seed.py g1 5101 32 32
python seed.py g2 5102 32 32
python seed.py m1 5101 0 64
python seed.py m2 5102 0 64
python optimize.py gru1 g1
python optimize.py gru2 g2 --seed 5102
python optimize.py mlp1 m1 --h 0 --w 64
python optimize.py mlp2 m2 --h 0 --w 64 --seed 5102
python handling.py m1h mlp2/best.npy 8901 40
python control_search.py m1v m1h/best.npy 9011 1 44
```

GPU 用单独工作目录，复制 commands.py、joystick.py、learner.py、objects.py、cuda_ppo.py、run_gpu.sh、T/fitted.xml 及相应输入权重，保持输入子目录名。环境为 env/bin/python，Torch 2.10.0+cu130、warp-lang 1.20.1、MuJoCo 与 mujoco-warp 4.2.0。相邻 full 目录存放和旧入口共享的 .gpu.lock。这里按已解除游戏限制的全速模式运行，每次仅一个作业。RAM 是当时作业上限，按实际可用内存重核。采样和更新分别 CUDA 同步计时。保存最新模型、优化器、CUDA RNG、NumPy RNG、阶段与计数到临时文件后原子替换 latest.pt，同命令尾加 --resume 可在迭代边界续训。每次迭代重设物理世界，固定输入尺度无需运行归一化历史。不同 CUDA 运行不保证逐位一致。

```bash
export RAM=7100M
LENGTH=512 LR=.00010 bash run_gpu.sh rg1 g1/warm.npy 5101 1024 60
LENGTH=512 LR=.00010 bash run_gpu.sh rg2 g2/warm.npy 5102 1024 60
BASE=2 LENGTH=2560 LR=.00007 bash run_gpu.sh endurance rg1/g060.npy 5220 256 10
BASE=2 LENGTH=6400 LR=.00007 bash run_gpu.sh extended endurance/g010.npy 5250 128 4
BASE=2 LENGTH=768 REV=1 LR=.00018 bash run_gpu.sh revise rg1/g060.npy 8111 1024 56
BASE=2 LENGTH=768 REV=1 LR=.00018 MIRROR=0 bash run_gpu.sh free rg1/g060.npy 8111 1024 24
# 在 CPU 端的 T 收到 revise 目录后执行，传回 s32/g016.npy
python control_search.py s32 revise/g010.npy 9112 1 52 2
BASE=1 LENGTH=768 MODE=3 REV=1 LR=.00008 bash run_gpu.sh s3pol s32/g016.npy 9921 1024 42
BASE=1 LENGTH=768 MODE=3 REV=1 LR=.00008 DR=0 bash run_gpu.sh s3nom s32/g016.npy 9921 1024 32
cp s3pol/g042.npy s3final.npy
BASE=1 LENGTH=768 MODE=4 REV=1 LR=.000105 bash run_gpu.sh holdnet s3final.npy 9930 1024 46
```

rg1、rg2 使用 ac869dd 的初版 GPU 文件，初轮短回合 IMU 年龄近似固定、未跨 8 s。其后使用历史队列，调制电流积分按请求到达时间分段，每个控制拍 5 个物理子步，支持超过一拍的时延。PPO 反传切片 64 拍，GPU 每小批至多 192 段、3 轮。action 的噪声在 logits 加入，两个头输出按左右和差映射。CPU 复验另查激活后机身接触。GPU 固定载荷和预沉降条件，简化 IMU 噪声，不包含相同的逐接触退出路径。CPU 对象族包含独立阶次、相位、左右增益差、负载惯量、摩擦、偏置、振动、外力、滞后和突变。GPU 并未覆盖全部 CPU 对象。四世界 10.5 s 对比用 eg1 的本轮冷启动搜索支线，250 拍时左请求最大差约 4.3e-5 A，2100 拍可达 0.151 A、隐状态 0.036。见 [parity.txt](parity.txt)。该对照验证更新顺序和近似误差，不能证明所有模型在长闭环逐位相同。

其它筛选可用 `python gate.py holdnet/g020.npy`、`python assess.py rg1 rg2`。模型文件名首段决定网络宽度、是否反射和输入模式，保留原目录名。first、other、s3final、holdfinal、holdlate 分别为 rg1/60、rg2/60、s3pol/42、holdnet/20、holdnet/46。s32pilot 是 s32/16。m1final 为 m1v/28，m1scontrol 是另一条 MLP 续训 m1sppo/34。free24 与 revise24 使用同种子 8111，s3paired、s3nom 使用 9921 第 32 次。holdreset 和 reset 是逐拍清除 GRU 的反事实对照，其他状态仍在。主线采用实车反馈选点，盲测分布用于独立比较，未用于拟合网络。

## 字段与本地大文件

- results/real.npz 保存实车示例，键为策略名、下划线、MCU 组键和组内编号。每行 176 B，完整布局见 read.py 与上级 logs.py。seq 是控制拍，us、dt、lus、rus、infer、total 为微秒。mode 1 起立、2 平衡，owner 0 LQI 和影子、2 独立，net 0 Fit2、1 当前 GRU、2 MLP、3 为 555。角度 rad，速度 m/s 或 rad/s，volt 为 V。al/ar 为轮角，pl/pr 为外加电流，ul/ur 为最终双轮请求，act_l/r 为网络输出。LQI 时 act 是旁路值，LQI 的原请求可在未限幅时从实际施加减脉冲得到。lreq/rreq、ldist/rdist、lcomp/rcomp、lref/rref、liq/riq 为电机坐标的请求、等效扰动、补偿、最终目标、实测，单位 A。
- results/start_p.npz、k.npz、churn0.npz 分别是第三代起立、恒速和非预期接触轨迹。c 为 36 维对象参数，commands 是 v、yaw_rate、双探索量、左右附加 A、外力 N。data 是 arena.cpp 的 45 列，0 为秒，1:3 指令，3:11 估计，11:13 实际请求，13:17 电流与扰动，17:21 真行程、速度、俯仰、偏航角速度，24:26 目标，33:35 网络输出，35:37 脉冲前请求，37:39 轮角，39 接触或失败，40:45 滞后、IMU 年龄、驱动增益、电流时间常数、左增益。切片按 Python 右开。
- 仓库根 local-artifacts/scratch 是本机完整档案，INDEX.md 与 SHA256SUMS 给出索引和校验。fresh1 到 fresh3 含 ELF、镜像、槽位、冻结输入、live/data.bin 与 events.log。其余作业按名保存最新检查点、轨迹和日志，未上传包含设备标识的串口原文。原始档案 T 下依次运行 `python audit.py fresh3`、`python frozen.py`、`python analyse.py`、`python archive.py`、`python tables.py`、`python compare_speed.py`、`python charts.py`。archive.py 依赖两轮仿真及原始作业目录。feedback.py 以批次和组键为参数。road_events.csv 用 `python return_test.py fresh1 fresh2 fresh3` 生成。

## 固件

仅在实验副本用 deploy.py，示例为第三代。前两代参数分别换成 rg1/g060.npy em1/best.npy 和 s3pol/g042.npy m1v/best.npy。已确认第三代独立目录生成的 main 与实测副本逐文件一致。固件模板来自现有 firmware，不手改正式版本。IDF v6.1.1、ESP32-S3、240 MHz、RTOS 1000 Hz、2 MB Flash，固定配置生成方法见[原构建说明](../rl200/reproduce.md)。

```bash
python deploy.py holdnet/g020.npy m1v/best.npy
# 在已加载 ESP-IDF 的终端，沿用上面设置的 T 和 R
idf.py -C "$R/firmware" -B "$T/fixed" -D SDKCONFIG="$T/fixed.cfg" -D PROJECT_VER=lqi-a06192b build
cp "$T/fixed.cfg" "$T/lab.cfg"
idf.py -C "$T/lab" -B "$T/board" -D SDKCONFIG="$T/lab.cfg" -D PROJECT_VER=fresh3 build
```

实车复现前确认现场、线缆、供电和停止手段，复位会转轮标定。仅在授权测试时从对应构建目录用 `esptool --chip esp32s3 -p "$PORT" -b 921600 --after no-reset write-flash @flash_args`。新建独立采集目录，运行 `python "$S/capture.py" balance_car.bin "$T/new/live"` 会显式复位。s 检查、v 冻结序列、待机数字选槽、r 为 LQI 和旁路、u 为直接起立。实验组定义在 road.py，o 无激励，w/W 双向，k/K 和 g/G 低速，d/D 较快，y 留出，p/P 和 i/I 是附加电流组。l 对应 LB，x 紧急停，s 核实，quit 只断串口。收尾从保存的 fixed 构建目录刷回正式版，复位核实版本和标定。不得把该实验副本作为日常固件。

### 第三代手柄试驾版 hold3-pad

用 `python deploy.py holdnet/g020.npy m1v/best.npy --gamepad` 导出，再按上面的实验构建流程使用 `-D PROJECT_VER=hold3-pad`。与 fresh3 使用相同的 holdfinal 权重及输入模式。试驾版固定槽位 1，保留串口遥测、s 状态查询和 x 急停，串口不能起立、注入动作或换网络。上电标定后待机，Xbox 连接并回中后按 RB，从起立首拍开始由第三代 GRU 独立输出。左摇杆纵向控制前后、右摇杆横向控制转向，LB 停止，再次按 RB 仍使用第三代。手柄断开时指令回零，平衡继续。与默认实验构建的串口 u 起立区分开。

### 手柄满量程调整 hold3-pad06

在同样的 `--gamepad` 导出命令下使用 `-D PROJECT_VER=hold3-pad06`。从此版起，试驾固件的前后满杆为 ±0.60 m/s，左右转向满杆为 ±2π/3 rad/s（±120°/s）。手柄输入沿用原有 3% 死区和线性映射。仅修改手柄试驾版两项常量，不改默认 LQI、历史回归、权重、保护或控制周期。限制作用于指令，车体的瞬时速度可以越过指令值。

完成 CPU 环境准备后执行 `python pad_brake.py`。按 12 个相同对象种子、正反及四象限，模拟 Xbox 16 位摇杆量化、5～20 ms 报告保持、推杆和回中斜坡，比较同杆量下的第三代网络。每组均跑满 12 次。[原始表](results/pad_brake.csv)里的 brake_m 是从收到精确零指令开始的最大纵向偏移绝对值，按仿真车体真速度积分。未计入回中过程已走过的距离，也没有模拟无线丢包。

|杆量|旧版回中后偏移中位|新版回中后偏移中位|
|---|---:|---:|
|直行满杆|29.1 cm|19.8 cm|
|直行半杆|14.1 cm|8.9 cm|
|短促满杆|21.7 cm|16.8 cm|
|双轴满杆|29.3 cm|19.6 cm|

满杆直行原版回中时速度中位 0.932 m/s，随后峰值中位 1.071 m/s。新版分别为 0.682 和 0.729 m/s。第三代回中时会把相对位置参考重置到当前里程，由策略自己决定减速。新版回中前一拍和首个零指令拍，沿原行驶方向的共模请求中位从 0.084 A 变到 1.431 A。车轮前送可以帮助车身后倾，但该策略随后仍有明显滑行和回摆。首次降至 0.03 m/s 以内约 0.65 s。回中后约 3 s 内同时满足纵向速度绝对值低于 0.03 m/s、偏航角速度绝对值低于 0.1 rad/s 且保持 300 ms 的只有 4/12。该判据仅用于分析。不能把降低摇杆指令带来的变化解释成相同车速下制动能力增强。
