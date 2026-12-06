# LQI 平衡控制器（2026-12-06）

分支 `codex/foc-400hz-lqi` 从 `codex/foc-400hz-pid` 的 `07ff374` 创建。原 PID 分支保持不变。

## 控制律

用 200 Hz 离散 LQI 替换位置 P、速度 PI、俯仰 PID 和偏航 PID 的级联计算。物理状态为位置、速度、俯仰、俯仰角速度、航向、航向角速度，新增位置和航向误差积分；输出直接是左右电流之和与右减左电流，之后分配至各轮。400 Hz 电流环带宽设置、DOB、传感器采样、开环对齐回转、支撑板起立及 RB/LB 路径保留。

`design_lqi.m` 在 Windows MATLAB R2025b 实际运行，用 `c2d` 和 `lqi` 计算增益，并与显式增广系统的 `dlqr` 核对。离散积分采用输出计算后的 `Ts*(reference-measured)`，与 [MathWorks lqi 定义](https://www.mathworks.com/help/control/ref/ss.lqi.html) 一致。增益生成文件为 `controller/lqi_gains.h`，对应参数、模型、权重和极点见 `design.json`。

机械质量/惯量来自仓库 CAD 与称重；Kt=0.011814 Nm/A 来自 700 KV 的名义换算，未作为新的实测辨识结果。设计检查了 0.6–1.4 倍执行增益、4–6 ms 周期以及额外一拍执行延迟，线性闭环极点均位于单位圆内。

运行时保留单轮 ±4 A 电流约束，优先保证平衡电流。位置/航向积分分别限制为 ±0.3 m·s、±0.5 rad·s；限流时只允许减轻饱和的积分方向。手柄运动与松杆停车参考生成方式沿用原分支，跨 ±π 的航向误差取最短方向。

## 代码与验证

纯观测坐标转换和 LQI 运算放在 `balance_control.cpp`，任务调度与起停仍在 `balance.cpp`。`check_lqi.cpp` 编译并调用实际固件控制代码，配合 MATLAB 导出的离散对象测试初始俯仰、位置/航向阶跃、恒定扰动、增益失配和执行延迟，同时检查限流积分及航向绕回。12 组闭环场景及边界检查均通过，详见 `check-lqi.log`。

串口调参入口改为 `LQI kx kv ktheta komega ki_pos kyaw kyawrate ki_yaw`，不再接受旧 PID `TUNE`。遥测字段 `velocity_integral` 改为 `position_integral`，单位 m·s；`target_pitch` 现在是俯仰配平/偏置参考，`target_speed` 是限幅后的直接速度参考，不再是级联中间量。

## 实机记录

最终固件 ELF SHA256 为 `51adea6fa121718306737961733f21bd0b6d21d79fa250855c36ec265012396d`，构建和写入校验成功。启动日志确认两侧编码器 `CONF=0x0300`、对齐完成、手柄断连。通过串口 `LIFT` 从支撑板自行起立并由 LQI 接管；随后用 `POSE` 移回画幅中间。

本轮验证矩阵：

| 记录 | 内容 | 时长 |
|---|---|---:|
| `floor-static-initial.csv` | 初步静止保持 | 25 s |
| `floor-step08.csv` | ±0.08 m/s，4 次脉冲 | 17 s |
| `floor-step16.csv` | ±0.16 m/s，6 次脉冲 | 23 s |
| `floor-manual16.csv` | ±0.16 m/s，6 次松杆制动 | 23 s |
| `floor-yaw08.csv` | ±0.8 rad/s，6 次转向 | 23 s |
| `floor-position06.csv` | 6 cm 位置阶跃，2 次往返 | 17 s |
| `floor-sine05.csv` | 0.08 m/s、0.5 Hz，4 周期 | 13.02 s |
| `floor-combo.csv` | 0.08 m/s 与 0.6 rad/s 叠加，0.5 Hz，2 周期 | 9 s |
| `floor-static.csv` | 最终静止保持 | 125 s |

9 段共约 275 秒有效记录，均以 `complete_holding` 结束，无故障、运动越界或记录到的控制饱和。MATLAB 实际重算结果见 `ground-summary.json`、`ground-metrics.json`，曲线见 `ground-response.png`。

| 指标 | PID + 相同 DOB 的前次记录 | LQI 本次 |
|---|---:|---:|
| 静止后 115 s 速度 RMS（排除前 10 s） | 0.832 mm/s | 0.882 mm/s |
| 同窗口里程计位置峰峰值 | 0.2 mm | 2.1 mm |
| 同窗口航向峰峰值 | 0.086° | 0.390° |
| 0.16 m/s 脉冲速度误差 RMS | 0.07166 m/s | 0.07662 m/s |
| 脉冲速度峰值 | 0.2913 m/s | 0.2706 m/s |
| 脉冲 50% 响应中位数 | 0.261 s | 0.300 s |
| 松杆模式速度误差 RMS | 0.05752 m/s | 0.05922 m/s |
| 松杆模式 50% 响应中位数 | 0.219 s | 0.299 s |
| 松杆后进入 ±0.02 m/s 并保持 0.3 s 的时间中位数 | 0.750 s | 0.770 s |
| 转向时前后速度 RMS | 0.02937 m/s | 0.03924 m/s |
| 转向角速度误差 RMS | 0.10670 rad/s | 0.13702 rad/s |

这是可运行并经过实测的首版 LQI，不代表增益已全面优于 PID。当前脉冲速度峰值较低，但响应和部分误差指标稍差；本轮保留 MATLAB 设计的统一增益，不继续扩展为长期整定。两组是不同次物理运行，初始姿态与线缆受力不同，不能将所有差异归因于控制器。速度与位置分别来自编码器观测器和里程计，摄像头未做独立亚毫米定位。手柄按键路径未改，本轮使用串口验证起停与运动，未重做真实 RB/LB 按键测试。

`timing.txt` 记录 LQI 调用墙钟耗时平均 30.18 µs、p99 96 µs、最大 965 µs（包含被高优先级任务打断的时间），仍低于 5 ms 控制周期。左右采样至 PWM 生效平均 109.36 / 113.09 µs、p99 均为 176 µs。累计统计中最大 IMU 观测间隔为 10.086 ms；50 Hz 测试 CSV 中最大控制间隔为 5.283 ms，没有记录到 ≥9 ms 的行，不能用降采样日志定位这次尾延迟，未发生故障停机。

完成采集后分步转向、平移至画幅中央区域，再发 `STOP`。最终 `ready=1 active=0 fault=0`，手柄断连，串口和摄像头采集已退出，见 `center-before-stop.jpg`、`parked-final.jpg`。

## 复现

在仓库根目录运行实际 C++ 控制器模型验证：

```sh
g++ -std=c++17 -O2 -Wall -Wextra -Iesp32/balance_car/user_lib experiments/lqi-20261206/check_lqi.cpp esp32/balance_car/user_lib/controller/balance_control.cpp -o /tmp/check_lqi
/tmp/check_lqi
```

在 MATLAB 执行 `design_lqi(输出目录)` 重算增益与模型，复制生成的 `lqi_gains.h` 到固件 `controller/` 后构建。`run_design.ps1`、`run_ground.ps1` 对应本机 Windows MATLAB 环境。日志、生成模型、构建配置和固件哈希均保存在本目录。
