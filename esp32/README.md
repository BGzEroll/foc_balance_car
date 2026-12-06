# ESP32-S3 实车固件

唯一生产工程为 `balance_car/`。本测试分支为 1 kHz LQI 平衡控制，FOC 每电机 5 kHz、PWM 10 kHz，电流环目标带宽 400 Hz；DOB、支撑板起立、开环对齐回转及 Xbox RB/LB 控制沿用。阶段结论见 [实验索引](../experiments/README.md)。

本测试分支改用 MPU6050 **200 Hz DMP，FIFO 输出四元数与校准角速度，共 22 字节**，ESP32 不再执行原 ESKF 和轮速航向零偏估计。本轮正式构建隔离诊断代码，IMU 独立输出、控制器按 1 ms 定时运行。实现及实测见 [DMP 时序与 1 kHz 测试](../experiments/dmp-runtime-20261206/README.md)；前一阶段记录见 [DMP 测试](../experiments/dmp-200hz-20261206/README.md)。

运行中的倾角退出阈值为 **86°**，按车身相对竖直方向的总倾角判断（俯仰与横滚共同作用）。超过阈值后退出平衡并发送零电流。该阈值由原先的 45° 放宽，以允许大幅松杆制动；这是保护阈值，不代表 LQI 在 86° 附近已有实测稳定性保证。支撑板起立阶段采用独立的起立判据。

## 构建

已验证环境为 ESP-IDF **6.1.1**，芯片 ESP32-S3。先在终端加载该版本的 `export.sh`。仓库的 `sdkconfig` 保留原有配置历史；复现最终实测固件使用归档的实际构建配置，复制为本地配置，避免工具版本迁移改写历史文件：

```sh
# 从仓库根目录执行；先加载本机 ESP-IDF 6.1.1 的 export.sh。
cp experiments/dmp-runtime-20261206/build-sdkconfig esp32/balance_car/sdkconfig.local
idf.py -C esp32/balance_car \
  -D SDKCONFIG="$PWD/esp32/balance_car/sdkconfig.local" build
```

生成文件位于 `esp32/balance_car/build/`，本地配置和构建目录均忽略。本分支实测固件哈希见 [本轮 firmware.sha256](../experiments/dmp-runtime-20261206/firmware.sha256)，恢复的 main 固件另见该实验报告。重新构建的 ELF 可能因路径或构建时间产生不同哈希。

需要烧录时，在确认实际串口后使用同一配置，例如：

```sh
idf.py -C esp32/balance_car \
  -D SDKCONFIG="$PWD/esp32/balance_car/sdkconfig.local" \
  -p /dev/ttyACM0 flash monitor
```

## 代码入口

| 路径（相对 `balance_car/user_lib/`） | 内容 |
|---|---|
| `app.cpp` | 系统初始化和任务启动 |
| `controller/balance.cpp` | 1 kHz 调度、起立/停车状态与手柄参考 |
| `controller/balance_control.cpp` | LQI 反馈、积分、限流与速度参考处理 |
| `controller/lqi_gains.h` | MATLAB 导出的当前增益 |
| `hw/motor.cpp`、`hw/motor_observer.h` | PWM、采样、FOC 电流控制及 DOB |
| `hw/sensor.cpp` | 编码器、IMU 和姿态处理 |
| `hw/gamepad.cpp` | Xbox BLE 报文及 RB/LB 输入 |
| `console_runtime.cpp` | 默认构建的运行命令 |
| `console.cpp`、`dynamic_test.h` | 仅诊断构建：实车动态测试和时序采样 |
| `current_probe.h`、`dob_probe.h` | 电流环与 DOB 试验采样 |

默认关闭 `CONFIG_BALANCE_DIAGNOSTICS`，不编译试验采样缓存、时序统计或调参控制台。串口 `STATUS` 查看设备状态及控制间隔，`IMU` 查看序号、FIFO 复位/坏包/丢包计数，`PAD` 查看手柄输入，`LIFT` 从支撑板起立、`START` 等待直立接管、`POSE 距离 偏航` 移动目标、`STOP` 停机、`ABORT` 锁存急停。诊断构建才提供 `DMP`、`TEST`、`DOB`、`LQI` 和 `TIMING`。测试命令及自动采集脚本见各阶段实验目录。主机模型检查入口见 [实验索引](../experiments/README.md#当前结果和复现)。

已移除未参与构建、未被调用的旧 `test.cpp/test.h` 定速测试代码；需要查看时可从 `84c6cc0` 或更早提交取回。`user_lib/` 中遗留的本地 Wi-Fi/OTA 凭据不参与当前构建，保留在本机并由 Git 忽略。
