# 制动和线缆实验复算

## 先复算已有结果

从仓库根目录开始。Linux，g++、clang-format、Python 3.13、NumPy 2.5.5、MuJoCo 3.16.0、Matplotlib 3.11.2。绘图优先使用 Noto Sans CJK SC。T 必须是独立的绝对路径，以下均不打开串口。

```bash
export R=$PWD S=$PWD/experiments/scratch E=$PWD/experiments/rl200
export C=$PWD/experiments/cable D=$E/full T=$(mktemp -d)
export PYTHONPATH=$C:$S:$D:$E OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
cd "$C"
python -m venv "$T/env"
source "$T/env/bin/activate"
python -m pip install numpy==2.5.5 mujoco==3.16.0 matplotlib==3.11.2 pyserial
python unpack.py
python ../scratch/build.py
python build.py
python checks.py
python history.py
python report.py
python plots.py
python diagnostic.py
python evaluation.py replay 874470 20 1 holdbrake.npy catch/g008.npy
python qualify.py holdbrake.npy catch/g008.npy
python match.py holdbrake.npy candidateA/g024.npy balanced/g016.npy catch/g008.npy fine1/g018.npy
python post_stop.py
python examples.py
python rig.py catch/g008.npy
```

模型和 JSON 配置分别存于 [models.npz](results/models.npz) 和 [models.json](results/models.json)。选择 catch/g008.npy，SHA-256 为 `2df95f29439af5e057119fed15caa8f9b9e834bf8ab1ff34829f4452353ff9fc`。unpack.py 会恢复目录名，engine.py 读取配置，不从模型名前缀猜测模式。原基线另取 ../scratch/holdbrake.npy。独立目录已经重建，两组各 580 条与 WSL 原运行的退出判定全相同。C 的回退数值最大绝对差不足 0.001 mm。后续 D 加入了上拍指令编码选项，因此当前导出 C 的源码比留档多一个 encoding=0 参数，运行行为按此对照，不把新编译镜像当成实测固件。

历史基线复算用 ../scratch/results/brake/records.npz 和从当次实车前史还原的 [heading.json](results/heading.json)。窗口开始到归零 220 拍预热，使用实测上一拍请求。局部敏感性只改归零拍输入或隐状态。diagnostic.py 中 ref 1=旧锚点，0=全程屏蔽纵向位置，2=停车延迟捕获，3=松杆后不使用位置，4=每拍清 GRU。诊断中的 world +X 不随车头翻转。旧数据和新测试的方向分别记录。

## 动力学和时序

- 200 Hz，每拍先读观测再发布动作，底层 1 ms × 5。cable.cpp 和 CPU 训练、验证共用同一入口。GPU 在 PyTorch 上做优化，本轮未使用旧 Warp 路径，因而训练和复验不需要维护两套线缆力实现。
- 现有 36 维对象配置见 ../scratch/objects.py，增加第 37 个元素为质心前后偏移。保留已有摩擦、周期扰动、左右差异、执行器时间常数、母线、电流限幅、轮地滚阻和惯量变化。峰值电流请求仍为每轮 ±4 A。plant.cpp 只额外暴露分段电流积分最后有效子段的 DOB 注入量，保留精确零处理。8 s 的混合突变仅在显式 c[18] 开启时有效。checks.py 在 1.6、7.995、8、8.005 s 检查切换时刻，并用 10.095 s 普通回合确认不自动切换。
- 动作数组共 17 列。0:2 为指令，2:4 为训练探索，4:6 为试验电流，6 为世界 X 额外外力，7:9 为绳朝向，9 松弛量，10 刚度，11 阻尼，12 高度，13 侧偏，14 最大张力，15 世界 Y 额外力，16 独立偏航力矩。切片右开。每 5 ms 将机体连接点旋转到世界坐标，使用初始连接点相对当前点的方向投影减松弛量，正伸长才计算弹簧和阻尼。含连接点转动速度，张力只拉不推。力矩为相对质心的力臂叉乘外力。施力经世界系进入物理引擎，车头旋转自然改变纵向分量。原对象小偏力仍可存在，free 指没有新增牵引。采用一根等效软线，未辨识两条现实线各自的张力、地面缠绕或摩擦。
- 输出前 30 列沿用 ../scratch/arena.cpp。30、31 两个参考计数，32 电压，33:35 两个策略 logits，35:37 观测中的补偿，37:39 世界位置，39 失败原因，40:42 世界附加外力，42:44 俯仰/偏航力矩，44 张力，45:50 延迟和驱动参数。观测不含这些真值。仿真位移主要用车头方向速度积分，弧线另存世界坐标变化，真实试验使用车轮里程。

## 训练和回归

WSL 上的环境需 env/bin/python、PyTorch 2.10.0+cu130、NumPy、同 ABI 的 libmujoco.so.3.16.0。将仿真库和 fitted.xml 放到训练工作目录，连同本目录脚本、holdbrake.npy 和 ../scratch 下的 objects.py、joystick.py、pad_brake.py。实际路径使用相邻 rl200 的共享库、相邻 full 的统一 flock 锁和用户 systemd。已解除游戏算力限制。启动前可用显存约 13,043 MiB、WSL 可用 14,929 MiB、swap 空闲 4 GiB、磁盘空闲 936 GiB。每组串行启动，内存上限 6000 MiB，实测最高 cgroup 约 3.77 GiB、Torch 2041 MiB。没有 OOM kill。完成后确认训练作业退出。物理采样按进程隔离 MuJoCo 世界。

```bash
export T=$PWD OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LD_LIBRARY_PATH=$PWD/../rl200
env/bin/python cold.py
bash train.sh stage1
env/bin/python refine_cable.py rb b22/g012.npy 7921 40 0
env/bin/python refine_cable.py rc c26/g012.npy 7921 40 0
env/bin/python mix.py
bash train.sh stage2
# 以下从 A 上车后发现的短指令欠跟踪继续
env/bin/python refine_cable.py adjust candidateA/g024.npy 84511 40 2
env/bin/python refine_cable.py adjustC historyC/g024.npy 84512 40 2
env/bin/python feedback.py
bash train.sh stage3
env/bin/python middle.py
bash train.sh stage4
# 以下在 B 持续受拉未捕获反馈后继续
bash train.sh stage5
ENCODING=1 bash train.sh stage6
ENCODING=2 bash train.sh stage7
env/bin/python steering.py
bash train.sh stage8
```

stage 文件每行按作业、维度、父权重、种子、迭代数、并行世界数、标准回合拍数、辅助损失系数、训练版本、学习率、参考配置、是否反射排列。stage1 首次运行未压平 cuDNN 参数，后续显式 flatten_parameters，计算图等价。每第五批回合长度翻倍，世界数减半。检查点原子替换 latest.pt；使用同一行参数末尾追加 --resume 从完整迭代边界恢复。CPU 抽样按迭代和世界编号播种，CUDA RNG、Actor、Critic、辅助头和优化器同存。

旧权重迁移时将原始输入投影、GRU 输入和直连矩阵按 engine.transfer 映射，俯仰正弦换号，轮速差与电流共差模拆成左右列，DOB 等效扰动按未饱和比例映射成补偿，未对应列小随机初始化。C 的主线依次使用 b22/12、rb/15、mb15_10、candidateA/24、adjust/5、driveB、candidateB/32、middle5、balanced/16、catch/8。middle5 是本轮同根 A 和反馈后 PPO 的参数中点，随后重新训练，部署时始终只有一个冻结策略。C 谱系新增 PPO 有效拍 21,089,888，另有环境回报搜索 2,666,941、893,600 和 460,152 拍。全部 23 个 PPO 作业合计 81,777,788 拍，含未选分支，重复验证不计入。

PPO 切片 128 拍，使用真实片段初始隐状态，两个镜像各 32 维。采样和网络输出分开，预压缩噪声按实际概率计算比值。有效掩码剔除失败后的填充，失败不自举，时间上限从下一帧价值自举。复核中修正仅在最末额外观测之后发生接触时的训练终止归属。重新执行 repeat_train 的 32 次更新，得到与原 candidateB/32 逐字节相同的权重。其余 C 主线 PPO 每轮的终止数与实际缺拍量可排除这种末行误算。策略每拍只读当时及以前的输入。辅助标签滞后一拍，不使用未来命令。

[训练表](results/training.csv)中的 drive、yaw、brake、hold、hf、lift 是对存活交互均值的逐秒成本，按实际采样拍数加权。最后作业 24 轮各为 0.45、0.33、0.24、3.85、0.71、0.02 左右。正奖励基数 10，单拍乘 0.005，真失败额外减 6。制动窗口在纵向归零后约 0.5 s 使用绝对速度、反向速度和同向增速代价，后续用驻停和抖动成本。距离、最晚进入稳定和再启动还通过轨迹选择衡量，未把硬判据放入 Actor。训练期不惩罚正常行驶俯仰幅值。辅助头关闭时 aux_mse 为未加权诊断量。训练和推理对照在每次作业第一轮核对有效序列的 logits。

独立复验主种子 874470，辅验证 80823，低速 36431，偏航 882498，等速 623751，主动扰动 704191。每个验证 seed 按对象编号展开，手柄和载荷流与训练分离。evaluation.py 的参数为输出文件名、首种子、对象数、是否完整套件、权重路径列表。full=1 包含 29 组，按 case 和对象编号 j 定位。模型名后附 @mask、@clear、@free、@nodirect 只做消融。空白或 NaN 表示未观察到或不适用。方向性等速匹配、分组中位数、P90 和最坏值由 report.py 复算。[搜索日志](results/search.txt)包含独立随机根和回报搜索。训练系统的 C++ 始终使用相同的 1 ms 动力学与 200 Hz 观测。

## 板端

在 ESP-IDF 6.1.1 环境用上级实验的 sdkconfig，按照 [scratch 构建说明](../scratch/reproduce.md)生成独立副本，工程版本使用对应批次。固件标定会转轮，必须先确认现场。rig.py 只生成单独的实验副本。使用 ../scratch/capture.py，v 发送冻结序列验证，s 查询，待机 1 选原 holdbrake，2 选新策略，u 或居中 RB 从支撑首拍由所选网络接管；l 为 LB，x 紧急关断。L/R、U/V、X/Y、Z/M 为显式 MCU 实验序列，K 为低速序列。脚本输入期间以 MCU 指令为准，保留停止链。禁止把实验副本留车作日常手柄版。没有自动发运动的固件。

本机完整记录在仓库根 local-artifacts/cable，包括 cable0、cableA、cableB、cableC、cableD、repeat、restored、initial 和每个训练作业的目录。使用 T 指向原始目录执行 `python ground.py cable0 cableA cableB cableC cableD repeat`、`python checks.py real`、`python pack.py`。随后 report.py 和 plots.py 在独立仓库即可执行。恢复记录的 app 哈希和开工前逐字节读回一致，未改 NVS。真实手柄没有新打杆输入，无法独立评价无线端到端时延。

### 候选 C 手柄试驾版

在上述独立目录准备完成后运行 `python rig.py catch/g008.npy --gamepad`，用项目版本 `c-pad` 构建。此版上电标定后待机，固定槽位 2，居中按 RB 由候选 C 从起立首拍独立控制，LB 停止。保留 ±0.60 m/s、±120°/s 和原 3% 死区。串口仅保留遥测、s 查询和 x 急停。省略 `--gamepad` 仍生成上文的双槽实验副本。
