# 无传统教师的平衡车强化学习

`world.py` 复用第二阶段的三维接触、执行器和评估契约。Actor 读取 IMU、轮速、电流、电压、历史或当前原始命令。重力方向向量代替跨 90° 折返的欧拉俯仰角。环境可选 50、100、200 Hz，内部物理步长仍为 1 ms。训练代码不加载任何传统控制器。

`ppo_v3.py` 使用连续动作 PPO，支持回滚参数与 Adam 状态。 `sac_v3.py` 使用双 Q 值和自身交互回放。 `population.py` 用整段闭环回报更新反射 Actor 的参数分布。 `coach.py` 维护课程验证与检查点。 `evaluate_v3.py` 可独立比较基线。 `protocol.py` 保留旧门槛并冻结第三阶段的指令、动力学变化、测试场景与种子。

```bash
export FOCBAL_MODEL=/path/to/balance_car.xml
./run_wsl_limited.sh ppo --name scratch --hz 100 --reward shaped --symmetric --rollback
./run_wsl_limited.sh sac --name replay --hz 100 --reward shaped
./run_wsl_limited.sh evaluate --name sample_validation --model runs/scratch/best.pt --split val3
```

追加训练步数时，用相同名称和训练设置传入 `--resume`。启动器可以调整并行环境数和 rollout 批量，种群搜索会继续累计已完成的仿真步数。SAC 会恢复自身回放缓冲。迁移使用 `--parent` 并创建新运行名。在兼容的反射结构中，PPO 的 `--actor-only-parent` 可以增加隐藏层宽度和循环记忆，初始化的函数输出与父策略一致。大文件位于忽略目录 `runs/`。具体中断及可用检查点见 `研究状态.md`。

启动器需要 WSL 的用户 systemd 服务。两个任务槽可运行 GPU 训练。内存有余量时，额外允许一个 CPU 评价、导出或汇总任务。CPU 配额累计为七核等效，内存共享软上限 7 GiB、硬上限 8 GiB。训练和轻量任务的单项内存硬上限分别为 4 GiB 和 2 GiB。可通过 `FOCBAL_PYTHON` 提供现有的 MuJoCo Warp 环境路径。
