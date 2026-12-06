# 200 Hz DMP 四元数和角速度测试

从最新 main `9a45bf7` 创建 `codex/test-imu-dmp-200hz`。本轮最终需求为 **DMP 四元数 + 校准角速度**，去掉不需要的加速度、温度输出，并测量与优化 IMU 的 I²C 事务。

此前误解为仅四元数并由差分生成角速度的方案与失败记录已移入 [quaternion-only](quaternion-only/README.md)，其测试结论不代表当前方案。

当前 main 原本每 5 ms 连续读 14 字节原始传感器数据（不是 1 kHz 主机轮询）。DMP 输出选择 16 字节 Q30 四元数和 6 字节校准角速度，共 22 字节，200 Hz；gyro 转换系数为 π/(180×16.4)，不从四元数差分。硬件原理图 U5/MPU6050 的 INT（12 脚）为 NO_CONNECT，无法直接依靠硬件中断省掉 FIFO 就绪判断。

固件镜像与许可来源：见 [固定版本 i2cdevlib MotionApps 6.12](https://github.com/jrowberg/i2cdevlib/blob/a98805775f5c14b618387742d5ac6ac9c14e215e/Arduino/MPU6050/MPU6050_6Axis_MotionApps612.cpp)。镜像和配置补丁逐段回读验证。原 ESKF 与轮速航向零偏学习被移除，LQI 增益、电流环、DOB、手柄和 86° 倾角退出阈值保持。



## 2026-12-07 实测结论

**四元数＋校准角速度的数据输出已实现，但本轮未达到减少 I²C 事务的目的，直接沿用 main LQI 的落地控制也未通过。保留测试分支，不合并 main；实车恢复 main。** 不把前一阶段仅四元数的台架记录算作本版本验收，也不把解码相关性当作闭环稳定性。

### I²C 事务与耗时

| 项目 | main | 本次 DMP |
|---|---:|---:|
| 有效输出率 | 200 Hz 任务周期 | 静置实测 199.914 Hz |
| 每帧有效数据 | 14 字节（加速度、温度、陀螺仪） | 22 字节（四元数、校准角速度） |
| MPU 连续读取调用 | 每帧 1 次 | 每帧至少 2 次：长度、FIFO |
| 总读取调用 | 约 200 次/s | 38.30 s 窗口约 451.3 次/s |
| 长度查询平均完成时间 | 不需要 | 179.78 µs |
| FIFO 读取平均完成时间 | 不适用 | 613.72 µs |

`qgyro-final.log` / `metrics.json` 保留统计。DMP 约 251 次/s 长度查询、200 次/s FIFO 读取，额外查询来自 FIFO 尚未就绪；提交至完成的累计时间占窗口约 16.79%，包含驱动/调度开销，**不是逻辑分析仪测得的纯 SCL 忙占比**。右编码器观测年龄均值 212.87 µs、最大 1350 µs；IMU 周期误差均值 290.38 µs，最大 5508 µs，不能只引用平均值掩盖尾部延迟。该时序窗口为电机停机状态，不能当作满负载指标。

在电机无输出的初始化阶段实际做了两种读法试验：

1. 从 `0x72` 连续读取 24 字节，前面是长度，后面出现 `0x68` WHO_AM_I 等普通寄存器，并非完整 FIFO 包（`qgyro-startup.log` 中 `DMP_BURST_PROBE`）。
2. 先读取 `0x72` 的两字节长度，再不发送地址直接接收 22 字节，结果以 `68 00 ...` 开头，四元数模长 2.564937，解码失败（`pointer-probe.log` 中 `DMP_POINTER_PROBE`）。

因此最终实现仍显式设置 FIFO `0x74` 地址，移除了临时探针。AS5600 已验证的保留指针读法不能直接套在 MPU6050 上。作者原理图 `PCB/ESP32 Arduino SimpleFoc平衡车/sch/SCH_V4/MCU_SCH_V4.esch2` 的 U5 INT/12 为 NO_CONNECT；本次没有接线变更。没有为了省查询盲读空 FIFO；空 FIFO 返回值并不能作为新样本，见 [MPU 寄存器手册](https://dfimg.dfrobot.com/enshop/image/data/SEN0142/RM-MPU-6000A.pdf) 的 FIFO_R_W / FIFO_COUNT 定义。

减少 ESP32 姿态计算和减少 I²C 事务是两个指标。这里移除了主机 ESKF，但数据包变大、读取调用增加；不能声称 DMP 自动改善总线负载。`attitude` 统计只含航向参考转换，DMP 解码已移到 FOC 所属任务，另列 `dmp_decode`（本窗口均值 27.05 µs），不能把原 ESKF 时间与新版 `attitude` 单项直接相减当作总 CPU 收益。

### 数据与落地记录

- 停机且校准稳定后的 21.944 s 窗口：199.914 Hz，没有新增 FIFO 复位、坏包或丢包；X/Y/Z 校准角速度标准差为 0.00111 / 0.00140 / 0.00118 rad/s。这个短窗口不是长期温漂或运动精度验收。
- `*-imu.csv` 为每组 400 点原生采样，先缓存后输出。起立记录 `qgyro-lift-normal-imu.csv` 中，校准角速度 X 与四元数差分的相关系数 0.9971，回归比例 1.0161；方向和量级基本一致。两者来自同一 IMU，不能当作独立真值或排除共同延迟。
- `qgyro-startup.log`：正支撑侧 RUN 在接管后达到 1.269 m/s，被测试限速终止。随后负支撑侧正常 `LIFT` 无额外 RUN 限速，保持 active 但持续摆动、漂移，靠近画幅边缘时执行紧急 STOP。没有把限速终止单独当作无法平衡的充分证据，也没有把 active 标志当作静止保持通过。
- `qgyro-final.log`：最终代码在负支撑侧再次 RUN，接管时速度 −0.8722 m/s，随后达到 −1.4768 m/s，触发测试运动限速。最终 400 点采样序号连续；事后无新增坏包、FIFO 复位或丢包。尚不能确定根因是 DMP 融合动态、反馈延迟还是起立接管条件，没有为了通过这次对照改 LQI 增益。
- DMP 最终版本首次启动在既有 AS5600 配置回读处出现一次 NACK 并自动重启。随后恢复的原 main 二进制也在同一类回读处出现一次 NACK 后重启成功，记录均保留。未确认该启动问题的根因，不新增通用重试层掩盖。

DMP 自动零偏校准有收敛过程：本轮启动约 25 s 时静止 gyro-X 仍约 0.078 rad/s，约 40 s 后接近零。8 s 发布等待不代表校准已完全收敛，电机对齐后的运动也会影响校准；所有上述落地起立都在检查角速度静置收敛后进行。本测试版本不提供即开即用的校准完成判定。

尚未完成本版本稳定静止保持及动态跟随验收，没有据此宣称它能替代 main，也没有将既有仅四元数台架激励计入当前版本通过项。

## 复现与记录

```sh
cp experiments/dmp-200hz-20261206/build-sdkconfig esp32/balance_car/sdkconfig.local
# 加载 ESP-IDF 6.1.1 环境后：
idf.py -C esp32/balance_car -D SDKCONFIG="$PWD/esp32/balance_car/sdkconfig.local" build
g++ -std=c++17 -O2 -Wall -Wextra -Werror experiments/dmp-200hz-20261206/check_quaternion.cpp -o /tmp/check-dmp
/tmp/check-dmp
python3 experiments/dmp-200hz-20261206/analyze.py
```

最终候选二进制及 ELF 哈希见 `firmware-final.sha256`，二进制留在本机 `local-artifacts/dmp-200hz/qgyro-final.*`。`DMP` 状态字段为 `timestamp_us sequence fifo_bytes fifo_resets bad_packets empty_reads dropped_packets norm qw qx qy qz EulerX EulerY EulerZ gyroX gyroY gyroZ`；角度 rad、角速度 rad/s。`DMP PROBE` 捕获 400 点原生序列，`TIMING START/END` 采集时序。`capture.py` 的 `IMU ON` 约 40 Hz 轮询状态，只用于计数与低频趋势，不代替 200 Hz 原生记录。打开串口会使板复位，须先停机。

### 实车收尾

恢复 main `9a45bf7`（实际二进制 SHA256 `69428708eb5e2100766994247c7e9a2c905494e1f70c36dba4ccb3c630a9364b`），完成正支撑侧起立及 25 s 静止保持。`restored-main-hold.csv` 的后 15 s 速度 RMS 为 1.78 mm/s，轮侧里程峰峰值 2.1 mm，无限流样本；这是恢复检查，不是 DMP 测试成绩，也不是外部位置真值。前一阶段 main 负支撑侧及往返测试位于 `quaternion-only/`。

随后用 main 移回画幅中部再 STOP，最终串口为 ready=1、active=0、fault=0，记录见 `restored-main-final.log`、`verification.json` 和 `final-stopped.jpg`。main 与 origin/main 未改动。
