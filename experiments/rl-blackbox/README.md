# 纯 Iq Actor 实验

基准为 main 的 9a45bf766a9fcf7d1fd52717cf701b61615f764a。本目录保存 MuJoCo 训练与实车控制核心的仿真对照、串口 RAM HIL 固件和实验脚本。训练在 WSL CUDA 上执行，评估可使用 CPU。生成的轨迹、权重、固件镜像和报告不进入普通 Git 历史。

- code/car_env.py 以仓库原有三刚体 MJCF 为基础，使用真实接触地形，统一电流限幅、执行器模型和观测时序。
- code/baseline.cpp 调用原项目的测量状态 LQI 与手柄参考函数，附可选的原编码器 DOB 方程。主机仿真的 DOB 采样周期与固件实际编码器任务有所不同。
- Actor 的推理仅做浮点矩阵、ReLU 或循环网络、tanh 与电流映射。转矩常数来自标称 KV，机械参数来自项目 CAD。训练侧允许参考 Teacher，运行侧没有 Teacher。
- hil 是完全在 RAM 上运行的独立 UART 程序，只启用 UART，协议没有实际电机输出入口。

## 复跑

使用 Python 3.12/3.13 与 NumPy、SciPy、PyTorch、MuJoCo 4.2。GPU 训练另需 mujoco-warp 和支持 RTX 50 系列的 CUDA PyTorch 构建。实测采用 WSL RTX 5060 Ti。视频使用 MuJoCo EGL、Mesa D3D12 和 ffmpeg，具体渲染器在视频 JSON 中。

```bash
# 在实验目录中运行
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python code/contact_audit.py
python code/retune_lqi.py
python code/identify_archive.py
python code/evaluate.py --name LQI_dob_v2 --dob
python code/ppo.py --name raw128_s202 --seed 202 --n 1536 --horizon 96 \
  --width 128 --history 2 --steps 12500000 --curriculum 5000000 \
  --batch 6144 --std .16 --tracking 2.1
python code/evaluate.py --name raw128_s202_v2 \
  --path models/raw128_s202/best.pt --history 2
```

其余训练参数在各检查点的 args 中，复制原运行参数后增加 --resume 与新的 --steps 即可继续。恢复模型、优化器、随机数和步数后从新的环境初始化。旧里程计模型快照、旧地形评估和机制修正记录均作为诊断数据保存。

将本目录单独复制使用时，可用 FOCBAL_REPO 指向仓库工作树，用 FOCBAL_MODEL 指向原 MJCF 或交付中 model/balance_car.xml。可在已有 MATLAB 输出基础上运行当前复核程序。baseline.cpp 直接调用实验基准提交的 balance_control.cpp，不需要手工复制 LQI 公式。

## ESP32-S3

```bash
python code/export_hil.py models/student64/best.npz --install
cd hil
idf.py -B build set-target esp32s3
idf.py -B build build
cd ..
# 保持同一串口文件描述符跨越 ROM 下载与推理，避免 USB CDC 重开引发重启
python code/serve_hil.py hil/build/foc_actor_hil.bin --serve 18541
```

HIL 的物理端用 code/hil_run.py。该程序接受本地端口或 SSH 反向转发端口。主机只把 S3 输出施加到 MuJoCo。HIL 固件在设备 RAM 内运行，只链接 UART。若要测试真实传感器观察，用 `-DBALANCE_SHADOW=ON` 另建 RAM 镜像，并经 code/run_shadow.py 采样。该镜像链接原传感器模块，但没有电机驱动。

完整实车实验代码通过 `idf.py -D BALANCE_EXPERIMENT_ACTOR=ON build` 选中。保留状态机、方向变换、电流环和安全保护，关闭机械 DOB 电流注入。此模式仅做了构建验证。台架没有发非零电流，支撑板自动起立也尚未实体试验。不要把 HIL 固件烧写到启动分区。

## 归档

本机可见产物位于本会话生成目录的 outputs/FOC-BalanceCar-RL。实验报告、视频、逐轨迹 NPZ、模型检查点、GPU 日志、固件和校验值放在该目录。Flash 备份含设备数据，仅保存在隔离工作目录，不进入 Git 或交付打包。源提交及产物清单对应见 INDEX.md 和 SHA256SUMS.txt。

## 结果

[报告和校验索引](results/README.md)。完整轨迹及视频的准确位置在该索引。最终比较使用修正后的轮地摩擦优先级和坡面起始接触，旧版本保留为诊断。原项目主分支未合并。
