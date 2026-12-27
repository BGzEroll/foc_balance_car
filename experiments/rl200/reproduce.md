# 复现与记录索引

历史版本请在 63c3d69 运行下述命令。当前分支已修正对象和 Warp 训练入口，见[全参数复现说明](full/reproduce.md)。
从仓库根目录开始，保留 Git 历史供回放读取 fed8677。正式固件改动仅 a06192b。实车 A/B 记录在 084a852，三维对象在 8984495，训练及冻结对照在 3737ba1，部署与实车数据在 0642902。下面命令以本分支最新版为准。构建和计算不会给车上电。

## 在新目录复算

Linux、g++、Python 3.13、NumPy 和 MuJoCo 3.16.0。绘图另用 matplotlib 和 Noto Sans CJK SC。为避免覆盖实测归档，先把需要按相对路径读写的数据复制到新的输出目录。T 需保留为绝对路径。

```bash
export ROOT="$PWD" E="$PWD/experiments/rl200" T="$(mktemp -d)"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -m venv "$T/venv"
source "$T/venv/bin/activate"
python -m pip install numpy mujoco==3.16.0 matplotlib pyserial
python "$E/replay.py"
python "$E/build.py" "$T"
cd "$T"
cp "$E"/{ground,board}.npz "$E"/policy555.npy .
python "$E/compare.py" ground.npz
python "$E/motion.py"
python "$E/calibrate.py"
python "$E/contact.py"
diff -u "$E/validation.csv" validation.csv
python "$E/audit_actor.py"
python "$E/export.py" policy555.npy "$T"
python "$E/evaluate.py" val 2 lqi policy731 policy555
python "$E/evaluate.py" test 6 lqi policy731 policy555
python "$E/blind.py" lqi policy555
python "$E/gate.py" policy555
python "$E/accept.py" policy555
diff -u "$E/blind_lqi.csv" blind_lqi.csv
sed 's/^policy555,/gpu555_g003_center,/' blind_policy555.csv | diff -u "$E/blind_gpu555_g003_center.csv" -
```

本机在独立目录用归档重跑，留出误差表和两份 102 条保留集逐行一致。不同架构、编译器和浮点库可能改变接触轨迹。校准先由 fit.txt 再选接触参数，最终训练和评估固定使用源码旁的 chosen.txt。首次调用评估或导出时会生成 fitted.xml。缩减的 ground.npz 只含实验相关帧，首行总帧数需以完整流及 ab.txt 为准。compare.py 的 A/B 标签来自本次命令顺序，若重新采集需按新事件序列对应。

[仿真轨迹](traces.npz)每条 24 列，键为模型名加下划线和工况名。第 0 列是时间，1–2 为速度及偏航指令，3–6 为俯仰、俯仰角速度、偏航、偏航角速度，7–10 为轮程、轮式车速和左右轮速，11–16 依次为左右请求、实测、扰动电流，17–20 为真实路径、纵向速度、俯仰、偏航角速度，21–23 为接触数、LQI 接管位、BADQACC。保存了起立行驶、反拨失败、制动、强延迟、长测各第一条。绘图时把 traces.npz、board.npz 放在当前目录，运行 plot.py。

## 权重与训练

旧仓库分支 codex/test-rl-blackbox 的 cf2d60ced5edc76efdf0863b36106d82e7c40276，路径 experiments/rl-blackbox-v3。旧归档 outputs/FOC-BalanceCar-RL-Phase3/ 的清单已核对，原始模型 r15_protected_motion/step_1766400.pt 的 SHA-256 为 4d3e069b35db0e2dd49b8f980fc5e7157ffe40a17b47c9e236dc826e238bf8d4。旧环境用 evaluate_v3.py 指定 --model、--name old_test --split test --n 8 和 --name old_final3 --split final3 --n 8。用 prepare.py 加该权重路径可导出 JSON。仓库已含 r15.json，复算新环境无需原始 .pt。

| 文件 | SHA-256 |
|---|---|
| r15.json | 4c9a69596b683a5b34be0f3312885cd89e81ff0895b363dcd09aa43add531330 |
| policy731.npy | d725c9ee79dd018348860201c5ae8e1189cfc59d96496222d56f9f8f3af32c45 |
| policy555.npy | e95dc5c8132ee437c276e2ecc0712dc2e1e1d8a6cc5a787a882d4edb3891d5e8 |

以下 CPU 命令沿用 T。先前的 PPO 对照使用 PyTorch 2.10.0 单线程，CPU 直接执行机械仿真。

```bash
cd "$T"
python "$E/cem.py" warm1 --seed 101 --parent r15 --level 3 --gen 20 --n 460 --pop 24
python "$E/cem.py" warm2 --seed 102 --parent r15 --level 3 --gen 16 --n 460 --pop 24
for d in 19 15 20; do python "$E/cem.py" scratch$d --d "$d" --seed 173 --gen 26 --pop 24; done
for w in 24 64 128; do python "$E/cem.py" wide$w --w "$w" --seed 173 --gen 12 --pop 16 --n 220; done
python "$E/cem.py" raw --flags 0 --seed 173 --gen 26 --pop 24
python "$E/cem.py" diff --flags 3 --seed 173 --gen 26 --pop 24
python "$E/scale.py"
python "$E/columns.py"
python "$E/ppo.py"
python "$E/evaluate.py" val 2 warm1 warm2 scratch19 scratch15 scratch20 wide24 wide64 wide128 raw diff scale731 scale732 ppo_warm ppo_cold
```

WSL 的独立训练目录放入 fitted.xml、r15.json、policy731.npy、policy555.npy、warp_check.py、warp_train.py 和 gpu.sh。使用支持用户 systemd 的环境，Python 解释器可由 PYTHON 指定。实测 PyTorch 2.10.0+cu130、warp-lang 1.20.1、MuJoCo 与 mujoco-warp 4.2.0。CPU 与 GPU 物理步进核对使用同一版本。GPU 训练简化了传感器和驱动动态，选优和最终复核全部回到 CPU 闭环。

```bash
python warp_check.py
bash gpu.sh 331 16
bash gpu.sh 332 12
bash gpu.sh 555 12
bash gpu.sh 601 8
```

[GPU 日志](gpu.txt)列为 GEN、种子、代号、中心得分、当代最高分、累计墙钟秒、工作时间比、Torch 峰值分配 MiB、Warp overflow。Torch 的数字不含 Warp、驱动及其他进程。新运行每代原子更新 latest.npz，含分布、下代序号、随机状态，意外中断可执行 bash gpu.sh 555 12 --resume。本轮早期归档只有各代 gNNN.npz，可直接评价。将 gpu331、gpu332、gpu555、gpu601 四个输出目录复制到 CPU 侧 T 后执行以下命令。可单独用仓库提供的 policy555.npy 复算最终成绩，避免 GPU 并行数值差异。

```bash
cd "$T"
python "$E/choose.py" gpu331 gpu332 gpu555 gpu601
python "$E/accept.py" gpu555_g003_center gpu601_g003_center
python "$E/gate.py" gpu555_g003_center
python "$E/export.py" gpu555_g003_center "$T"
```

## 固件与串口

使用 ESP-IDF 6.1.1、clang-format。激活 IDF 后保留上面的 ROOT、T、E，PY 指向安装了 NumPy 和 pyserial 的解释器。正式路径、试验路径和只用 Xbox 的策略副本各自构建。默认生成的 sdkconfig 来自 firmware/sdkconfig.defaults。三个试验版曾共用版本串 ab-a06192b，须按 [device.txt](device.txt) 的镜像和 ELF 区分。构建时间和目录会影响哈希。

```bash
cd "$ROOT"
PY="$T/venv/bin/python"
idf.py -C firmware -B "$T/fixed" -D SDKCONFIG="$T/fixed.cfg" -D PROJECT_VER=lqi-a06192b build
"$PY" "$E/standalone.py" "$T/standalone"
idf.py -C "$T/standalone" -B "$T/standalone-build" -D PROJECT_VER=actor555-200hz build
"$PY" "$E/instrument.py" "$T/lab"
"$PY" "$E/deploy.py" "$T/lab"
cp "$T"/{vectors,weights}.h "$T/lab/main/"
clang-format -i "$T/lab/main/"*.cpp
cp "$T/fixed.cfg" "$T/lab.cfg"
"$PY" "$E/baud.py" "$T/lab.cfg"
idf.py -C "$T/lab" -B "$T/lab_build" -D SDKCONFIG="$T/lab.cfg" -D PROJECT_VER=ab-a06192b build
```

只做 A/B 时省去 deploy.py 和拷贝两个头文件的步骤。在**独立的空目录**生成一份新副本。最终策略副本已改为 CRC 和 Base64，731 原始记录来自旧的十六进制采集，解码后的字段一致。最终无诊断导出没有串口入口，正常使用 Xbox 的 RB、LB。

烧录和采集会复位，标定会转轮。仅在确认实车位置和线缆后使用。PORT 指向本车的 USB 串口。ground.py 独占匹配的 CH343，打开后显式复位，以 1500000 波特率采集。下一段仅适用于实验副本。

```bash
cd "$T/lab_build"
esptool --chip esp32s3 -p "$PORT" -b 921600 --after no-reset write-flash @flash_args
"$PY" "$E/ground.py" balance_car.bin "$T/new_run"
```

每行一个命令。s 查询状态，v 核对向量，r 注入 RB 由 LQI 起立，t 在平衡后交给策略，u 在支撑板上直接启用统一策略，m 发出 1300 拍运动序列，l 注入 LB，x 调用原紧急关断，s 读回 low。quit 只关闭串口，不会停车。A/B 专用副本中 a 和 c 分别选 A 和 B，z 为独立归零序列。没有自动起立。试验结束先 l 再核对双轮请求和补偿，再 x 和 s 核对关断。复原正式固件使用 fixed 构建的 flash_args，正常复位后重新标定。

## 本地归档

仓库下 local-artifacts/rl200/INDEX.md 列出本机文件。以下目录均不随 Git 上传。

- ab1、actor731、actor555 下的 events.log 和 data.bin 是串口原始记录。两个策略目录含校验向量。actor555/upright.jpg 为地面相机静帧。无标定视频位移。
- fixed、lab_build、standalone-build 保存三个最终镜像、ELF、MAP，final.flash 与 restored.log 对应恢复。试验前两个镜像构建目录被复用，原始哈希已留存。
- gpu*/gNNN.npz、各策略目录、test_*.npz、blind_*.npz 保存搜索、复测与完整轨迹。WSL 训练目录保留副本。verifytest 是独立复算输出。
- 在含完整数据的本机，令 T 指向上述本地归档根目录，在另一空目录运行 pack.py、evidence.py，得到 ground.npz、board.npz、board.csv、timing.csv。原始测量单位和布局见 logs.py、board_check.py。每个实车样本的 us 是 MCU 时间，串口接收时间不用于控制延迟。
