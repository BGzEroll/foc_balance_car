# 实车实验索引

当前 `main` 采用 2026-12-06 的 LQI 精调版本，控制代码基准为 `84c6cc0`。本目录保留阶段报告、原始遥测、分析脚本、构建配置和固件哈希；淘汰候选也保留，便于复核参数取舍。

| 阶段 | 报告 | 代码基准 | 状态 |
|---|---|---|---|
| DMP 正式构建与 1 kHz LQI | [dmp-runtime-20261206](dmp-runtime-20261206/README.md) | `2199288` 后续测试 | FIFO 盲读、时序、台架及落地记录 |
| 200 Hz DMP 四元数＋角速度 | [dmp-200hz-20261206](dmp-200hz-20261206/README.md) | `9a45bf7` 派生测试分支 | 200 Hz 输出已测；未降低 I²C 事务，落地未验收 |
| 400 Hz 电流环与 PID 动态优化 | [dynamic-20261206](dynamic-20261206/README.md) | `0b798e6` | 历史基线，平衡控制已由 LQI 替换 |
| Xbox RB 启动、LB 停机 | [gamepad-20261206](gamepad-20261206/README.md) | `6bbed1c` | 按键路径沿用 |
| DOB 台架辨识和落地复测 | [dob-20261206](dob-20261206/README.md) | `07ff374` | 自适应 35–55 Hz DOB 沿用 |
| 首版 LQI | [lqi-20261206](lqi-20261206/README.md) | `a71e91a` | 已由下一阶段参数和参考处理替代 |
| LQI 实测精调 | [lqi-tune-20261206](lqi-tune-20261206/README.md) | `84c6cc0` | 当前版本，19 项最终实测 |

## 当前结果和复现

- [最终对比与局限](lqi-tune-20261206/README.md#最终实测结果)
- [19 项测试明细](lqi-tune-20261206/final-results.md)
- [原始记录哈希、样本数和完成清单](lqi-tune-20261206/final-manifest.json)
- [MATLAB 增益导出](lqi-tune-20261206/export_tuned.m)、[实测分析](lqi-tune-20261206/analyze.m)

在仓库根目录核验最终记录并运行实际控制代码的模型检查：

```sh
python3 experiments/lqi-tune-20261206/audit.py
g++ -std=c++17 -O2 -Wall -Wextra -Iesp32/balance_car/user_lib \
  experiments/lqi-tune-20261206/check_lqi.cpp \
  esp32/balance_car/user_lib/controller/balance_control.cpp -o /tmp/foc-lqi-check
/tmp/foc-lqi-check
```

模型检查不能替代实车验证。当前阶段的测试范围为速度指令 ±0.24 m/s、转向 ±1.2 rad/s、0.25–2 Hz 扫频和 125 s 静止保持；不代表所有指标优于旧版本，也未覆盖手柄配置的全部速度范围。

## 历史记录使用方式

旧报告中的固件接口、串口参数和检查程序对应表中的历史提交。复现旧控制器时使用对应提交，不把旧版模型检查直接当作当前固件的验收。原始 CSV 和 UART 日志不因目录收尾而改名、删减或重新采样；报告内的相对路径保持有效。

构建目录中遗留的旧测量数据、PID 原始摄像头序列和中间固件已压缩到本机 `local-artifacts/archive/`，经逐文件 SHA256 校验后才移除原副本。当前已烧录的 LQI 固件和此前 PID 固件包保存在 `local-artifacts/firmware/`。这些体积较大的本地档案不随 Git 克隆分发。
