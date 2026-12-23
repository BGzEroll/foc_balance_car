# 第二阶段 · 运动任务验收与持续记忆

基准提交 5954f5da3c7509276afc1a852cf7986985302b7b。原阶段在 experiments/rl-blackbox，保留旧评价、实验和权重。本目录只涉及仿真与训练。Actor 输出左右规范化电流经 tanh 和 ±4 A 物理限幅，上层无传统补偿。

- tasks.py 固定验证、测试、频率扫描和赛道检查点。测试种子与验证种子不同。
- metrics.py 分开计算存活、非零原始指令跟踪、制动与目标验收。纯静止和 20% 响应基准用于审计。
- plant.py 在原 CAD 接触模型上用车身实际碰撞和驻留判定失败。传输延迟与 q 轴电流滞后分开建模，对插入控制拍中的电流响应计算平均扭矩。Warp 错误与车体失稳单独记录。
- train.py 支持 MLP、流式 GRU 和辅助隐变量估计。GRU rollout 跨拍保留状态，episode 边界清零，PPO 按连续块截断反传。奖励仅在训练。
- evaluate.py 只以编码器、IMU、目标命令和训练权重运行 Actor。仿真真实世界位移用在评分端。原 LQI C++ 控制核心单独运行。preview.py 是有未来指令的线性受约束参考，不是车体上界或部署控制器。

## 复现

在本目录使用 Python 与 NumPy、PyTorch、SciPy、MuJoCo 4.2。GPU 训练另需 MuJoCo Warp、Warp 和可支持 RTX 5060 Ti 的 CUDA PyTorch。线性 QP 参考需要 OSQP。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python tests/test_contract.py
python code/evaluate.py --name still_audit --mode still --no-traces
python code/evaluate.py --name LQI_v2_test
python code/train.py --name gru_pair202 --seed 202 --arch gru --width 96 \
  --domain --chunk 32 --n 1536 --horizon 96 --batch 6144 --steps 11000000
python code/select_checkpoint.py gru_pair202
```

读取 runs/selected_gru_pair202.json 里的 picked.checkpoint，再用 evaluate.py 的 --model 参数运行 test。不能用测试集指标选择检查点。重复训练使用检查点中 args 字段的命令参数。续训使用同名目录、--resume 和目标 --steps，恢复优化器和 RNG 后重新采样环境。随机状态和优化器与各训练检查点一起保留。CPU/WSL 之间可用 FOCBAL_MODEL 指向原 CAD 模型 XML。上一阶段的 LQI 与模型来源是外部依赖，不需要复制固件或刷写小车。
