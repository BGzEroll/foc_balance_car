# 无传统教师的平衡车强化学习

`world.py` 复用第二阶段的三维接触、执行器和评估契约。Actor 读取 IMU、轮速、电流、电压、历史或当前原始命令。重力方向向量代替跨 90° 折返的欧拉俯仰角。环境可选 50、100、200 Hz，内部物理步长仍为 1 ms。训练代码不加载任何传统控制器。

`ppo_v3.py` 使用连续动作 PPO，支持回滚参数与 Adam 状态。 `sac_v3.py` 使用双 Q 值及仅由自身交互产生的经验回放。 `coach.py` 维护课程验证与检查点。 `evaluate_v3.py` 可以加载其他控制器用于独立对照。 `protocol.py` 保留旧门槛并冻结第三阶段的指令、动力学变化、测试场景与种子。

```bash
export FOCBAL_MODEL=/path/to/balance_car.xml
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python ppo_v3.py --name scratch --hz 100 --reward shaped --symmetric --rollback
python sac_v3.py --name replay --hz 100 --reward shaped
python evaluate_v3.py --name sample_validation --model runs/scratch/best.pt --split val3
```

追加训练步数时，用相同配置和名称传入 `--resume`。SAC 恢复自身回放缓冲。如果是迁移训练，使用 `--parent` 并创建新运行名，模型类型和观测维数须兼容。大文件位于本目录下的忽略目录 `runs/`。核对具体运行是否中断及可用检查点见 `研究状态.md`。
