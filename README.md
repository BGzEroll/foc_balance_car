# ZD2808 两轮平衡车

基于 ESP32-S3 的两轮平衡车。小车从支撑板自主起立，使用 Xbox BLE 手柄控制行驶和转向，松杆后制动并保持平衡。仓库包含固件、PCB、FreeCAD 装配、控制器设计和仿真模型。

本分支的[200 Hz 全参数强化学习与地面复测](experiments/rl200/full/README.md)记录了两批部署、双侧起立和新盲测。另见[原 555 实验](experiments/rl200/README.md)。默认固件仍使用修复后的 LQI。

![整车轴测图](mechanical/images/档案_整车轴测图.png)

## 硬件与控制

| 项目 | 配置 |
|---|---|
| 主控 | ESP32-S3 双核 240 MHz，ESP-IDF 6.1.1 |
| 机械 | 整车 402.5 g，轮径 65 mm，轮距 132.5364 mm |
| 执行器 | 两台 ZD2808，各 7 对极，双相电流采样 |
| 传感器 | 双 AS5600、MPU6050，两条 400 kHz I²C |
| 电机控制 | 每轮 10 kHz PWM 和 FOC 电流环，两组错相约 50 µs，q 轴带宽约 500 Hz |
| 低速补偿 | 三阶线性扩张状态观测器，固定增益 0.65，补偿上限 ±0.24 A |
| 整车控制 | 200 Hz ESKF 与 LQI，直接输出左右轮 Iq |

```mermaid
flowchart LR
    Pad[Xbox BLE] --> Control
    subgraph Core0[Core 0]
        ESKF[姿态估计] --> Control[起立与 LQI]
    end
    subgraph Core1[Core 1]
        Sensors[编码器和 IMU] --> Observer[轮速和扰动估计]
        Observer --> FOC[DOB 与双轮 FOC]
        ADC[ADC1] --> FOC
        FOC --> PWM[MCPWM 0 / 1]
    end
    Sensors --> ESKF
    Observer --> Control
    Control -->|左右轮 Iq| FOC
```

## 快速使用

先安装 Git LFS，加载 ESP-IDF 6.1.1 环境。更换手柄时先修改 [board.h](firmware/main/board.h) 中的 BLE 地址。

```bash
git lfs install
git clone https://github.com/BGzEroll/foc_balance_car.git
cd foc_balance_car
git lfs pull
idf.py -C firmware build
```

把小车放在支撑板上，给车轮和线缆留出空间。运行 `idf.py -C firmware -p /dev/ttyACM0 flash`，按实际端口替换设备名。上电后电机会自动扫角标定，约 18–20 秒后进入待机。详见[构建和使用](docs/build.md)。

| Xbox 操作 | 动作 |
|---|---|
| 摇杆回中后按 RB | 支撑板起立并进入平衡 |
| 左摇杆上下 | 前进、后退 |
| 右摇杆左右 | 转向 |
| 松杆或手柄断连 | 制动并保持平衡 |
| 按 LB | 退出平衡，撤销驱动电流，车体回落 |

## 工程入口

| 目录 | 内容 |
|---|---|
| [firmware](firmware/) | ESP-IDF 工程，应用源码在 [main](firmware/main/) |
| [hardware](hardware/pcb/) | 主控板、编码器板和电池板的嘉立创 EDA 专业版工程 |
| [mechanical](mechanical/README.md) | [FreeCAD 装配](mechanical/freecad/平衡车_最终.FCStd)、[模型档案](mechanical/平衡车模型档案.xlsx)、参数和参考图 |
| [control](control/) | [实车 LQI 复算](control/lqi/README.md)、[仿真 LQR 设计](control/lqr/README.md) |
| [simulation](simulation/) | [MuJoCo](simulation/mujoco/)、[URDF](simulation/urdf/)、[ROS 2](simulation/ros2/)、[Gazebo](simulation/gazebo/) 和 [MATLAB / Simulink](simulation/matlab/README.md) |
| [docs](docs/) | [硬件](docs/hardware.md) · [双核架构](docs/architecture.md) · [电机控制](docs/motor-control.md) · [平衡控制](docs/balance-control.md) · [构建](docs/build.md) |

## 资料来源

硬件与原始模型来自 ye harold 的[立创开源广场项目](https://oshwhub.com/yeharold/foc-balance-caresp32s3arduino)。装配关系、尺寸和质量依据实物补充，惯性参数由分件称重和 CAD 几何分布估算。上游资料沿用原项目的使用约定。

FreeCAD 源文件和网格使用 Git LFS。高精度 STEP、STL 和 OBJ 导出包见 [v1.0.0 Release](https://github.com/BGzEroll/foc_balance_car/releases/tag/v1.0.0)。解压后将其中的 `模型/导出的模型` 放到 `mechanical/exports`。CAD 导出使用毫米，仿真模型使用 SI 单位。
