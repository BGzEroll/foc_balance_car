# 第二阶段 · 运动任务验收与持续记忆

基准提交 5954f5da3c7509276afc1a852cf7986985302b7b。原阶段在 experiments/rl-blackbox，保留旧评价、实验和权重。本目录只涉及仿真与训练。Actor 输出左右规范化电流经 tanh 和 ±4 A 物理限幅，上层无传统补偿。

- tasks.py 固定验证、测试、频率扫描和赛道检查点。测试种子与验证种子不同。
- metrics.py 分开计算存活、非零原始指令跟踪、制动与目标验收。纯静止和 20% 响应基准用于审计。
- plant.py 在原 CAD 接触模型上用车身实际碰撞和驻留判定失败。传输延迟与 q 轴电流滞后分开建模，对插入控制拍中的电流响应计算平均扭矩。Warp 错误与车体失稳单独记录。
- train.py 支持 MLP、流式 GRU 和辅助隐变量估计。GRU rollout 跨拍保留状态，episode 边界清零，PPO 按连续块截断反传。奖励仅在训练。
- evaluate.py 只以编码器、IMU、目标命令和训练权重运行 Actor。仿真真实世界位移用在评分端。原 LQI C++ 控制核心单独运行。preview.py 是有未来指令的线性受约束参考，不是车体上界或部署控制器。
- imitate.py 和 imitate_gru.py 采集有因果观测的教师动作。在学习完成后部署接口只保留 Actor。direct_teacher.py 中教师能访问仿真中延迟前的状态，最终 Actor 的观测保持有延迟。
- render.py 用已记录的求解器姿态重新绘制时序对照，summary.py 由原始轨迹重算汇总统计与曲线。
- causal_mpc.py 使用延迟状态和保持当前指令的短预测窗。support_probe.py 从已沉降的车身接触姿势扫描有界 Iq 脉冲。export_policy.py 生成 FP32 推理权重与网络定义，并校验 NumPy 实现中的动作和持续隐状态。

## 复现

在本目录使用 Python 与 NumPy、PyTorch、SciPy、MuJoCo 4.2。GPU 训练另需 MuJoCo Warp、Warp 和可支持 RTX 5060 Ti 的 CUDA PyTorch。线性 QP 参考需要 OSQP。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python tests/test_contract.py
python code/evaluate.py --name still_audit --mode still --no-traces
python code/evaluate.py --name LQI_matched
python code/train.py --name gru_pair202 --seed 202 --arch gru --width 96 \
  --domain --chunk 32 --n 1536 --horizon 96 --batch 6144 --steps 11000000
python code/select_checkpoint.py gru_pair202 --split screen --n 3 --candidates 0
```

从 `runs/selected_screen_gru_pair202.json` 取 `picked.checkpoint` 并作为 `evaluate.py --model` 参数运行 `test`。`screen` 保留旧验证任务，加入高速反拨、复合命令、接缝以及低电压/时延验证。`test` 和 `sweep` 使用独立种子，模型实例化恢复随机数状态以保证逐拍传感器噪声一致。`stress` 扫描延迟和力矩常数、30 s 周期受扰与静置接触起立。`transfer` 对照已知载荷重整定和零样本策略。

重复训练使用检查点中 `args` 字段的参数。续训使用相同训练参数、同名目录及 `--resume`，可增加目标 `--steps`。旧版检查点保留优化器和随机数状态，新增检查点同时保留模仿锚点和累计耗时。续训会重新采样环境和循环隐状态。CPU/WSL 之间用 `FOCBAL_MODEL` 指向原 CAD 模型 XML。重新计算曲线使用 `python code/summary.py --primary 方法名`。`evaluate.py --mode forget` 每拍清空循环隐状态，`reset_mid` 在 3.1 s 清空一次。同名场景使用相同种子和扰动。
