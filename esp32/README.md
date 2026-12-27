# ESP32-S3 实车固件

固件工程为 `balance_car/`。本分支每轮 PWM 与电流环均为 10 kHz，默认沿用 200 Hz LQI、DOB 和 Xbox。直接 Iq 固件用 `-D DIRECT_IQ=ON`，台架固件用 `-D FOC_BENCH=ON`，两种都不运行 LQI。纯直接构建无扰动注入，台架默认关闭注入，可用 DOB 命令切换。默认 LQI 使用固定比例 0.65、上限 0.24 A 的补偿。新参数只在悬空状态验证。详见[三种构建与实测数据](../experiments/dob-20261227/experiment.md)。下面的历史哈希和落地实验对应原 main。

运行中的倾角退出阈值为 **86°**，按车身相对竖直方向的总倾角判断（俯仰与横滚共同作用）。超过阈值后退出平衡并发送零电流。该阈值由原先的 45° 放宽，以允许大幅松杆制动；这是保护阈值，不代表 LQI 在 86° 附近已有实测稳定性保证。支撑板起立阶段采用独立的起立判据。

## 构建

已验证环境为 ESP-IDF **6.1.1**，芯片 ESP32-S3。先在终端加载该版本的 `export.sh`。仓库的 `sdkconfig` 保留原有配置历史；复现最终实测固件使用归档的实际构建配置，复制为本地配置，避免工具版本迁移改写历史文件：

```sh
# 从仓库根目录执行；先加载本机 ESP-IDF 6.1.1 的 export.sh。
cp experiments/lqi-tune-20261206/build-sdkconfig esp32/balance_car/sdkconfig.local
idf.py -C esp32/balance_car \
  -D SDKCONFIG="$PWD/esp32/balance_car/sdkconfig.local" build
```

生成文件位于 `esp32/balance_car/build/`，本地配置和构建目录均忽略。实际测试固件哈希见 [firmware-final.sha256](../experiments/lqi-tune-20261206/firmware-final.sha256)。重新构建的 ELF 可能因路径或构建时间产生不同哈希。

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
| `controller/balance.cpp` | 200 Hz 调度、起立/停车状态与手柄参考 |
| `controller/balance_control.cpp` | LQI 反馈、积分、限流与速度参考处理 |
| `controller/lqi_gains.h` | MATLAB 导出的当前增益 |
| `hw/motor.cpp`、`hw/motor_observer.h` | PWM、采样、FOC 电流控制及 DOB |
| `hw/sensor.cpp` | 编码器、IMU 和姿态处理 |
| `hw/gamepad.cpp` | Xbox BLE 报文及 RB/LB 输入 |
| `servo.h`、`servo.cpp` | 直接模式的整车快照和车体坐标系电流 |
| `console.cpp` | 串口状态和控制 |
| `dynamic_test.h`、`current_probe.h`、`bench.h` | 仅台架版的时序采集、扫频与计算负载 |

串口 `STATUS` 查看设备状态，`PAD` 查看手柄连接和输入，`STOP` 撤销驱动目标。需要强制六路 PWM 为低时使用 `ABORT`，随后 `OUTPUT` 应回读 `forced_low=1`，复位后恢复上电流程。测试命令及自动采集脚本见各阶段实验目录。主机模型检查入口见 [实验索引](../experiments/README.md#当前结果和复现)。

已移除未参与构建、未被调用的旧 `test.cpp/test.h` 定速测试代码；需要查看时可从 `84c6cc0` 或更早提交取回。`user_lib/` 中遗留的本地 Wi-Fi/OTA 凭据不参与当前构建，保留在本机并由 Git 忽略。
