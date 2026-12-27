# 实时架构

[app_main](../firmware/main/main.cpp) 初始化手柄和电机，等电机任务完成硬件初始化，再创建平衡任务。陀螺仪零偏估计和两轮标定在后台推进。只有两个电机均已取得有效闭环采样、没有锁存故障时，控制任务才接受起立请求。

| 执行位置 | 入口 | 时序和职责 |
|---|---|---|
| Core 1，两个三级中断 | motor.cpp / pwm::interrupt | 两组 MCPWM 同优先级串行访问 ADC1。零点更新生效状态和保护，采样事件触发两次转换。 |
| Core 1，优先级 5 | motor_control | 轮询采样序号，先处理新电流，再推进 I²C。每轮 10 kHz。 |
| Core 0，GPTimer 中断 | sensor.cpp / wake_estimator | 唤醒等待 IMU 的平衡任务。 |
| Core 0，优先级 4 | balance_control | 每帧 IMU 更新姿态，处理待机和退出，起立与平衡使用同一策略发布成对电流。 |
| Core 0，优先级 3 / 1 | nimble_host / gamepad | 处理输入报告，扫描指定手柄并维护连接。 |

## 数据怎样跨核

1. [sensor.cpp](../firmware/main/sensor.cpp) 用 I²C 驱动初始化外设，运行中将命令一次写入硬件，轮询完成位并从 FIFO 取数。AS5600 连读保持 RAW_ANGLE 指针。右总线按时间表穿插 IMU 事务，完成后立即发起下一次编码器读取，再解析 IMU。
2. Core 1 直接使用本核的编码器结果。跨核读取时，短临界区保护各自带时间戳的左轮、右轮和 IMU 快照。三个时间戳独立，上层以 IMU 时间差积分。
3. Core 0 在首次等待前注册并启动上数 GPTimer。Core 1 发布 IMU 后把单次比较值重装为已过去的 0，由 Core 0 本地中断唤醒任务，避免采样核心直接承担跨核调度通知。通知用于唤醒，数据是否更新以时间戳为准。
4. 手柄通知写入摇杆快照，按键边沿提交起停请求。[balance.cpp](../firmware/main/balance.cpp) 在控制周期内接收请求。发布的两轮 Iq 共用一次临界区和一个命令时间戳。两轮各在下一个电流采样点取用目标，错相保持不变。
5. [电机反馈](../firmware/main/motor.cpp)在两轮各自的 FOC 拍内写入。整车任务在姿态更新后取得左右轮的实测 Iq、已采纳请求和补偿，解锁后取母线电压，再读取手柄。网络推理在锁外进行。随后发布新电流，下一帧从反馈确认电流环实际取到的请求。
6. sensor.cpp 中的 I²C、编码器和扰动观测由 Core 1 调用，姿态和航向估计由 Core 0 调用。轮速观测器以标定方向换算的实测 Iq 和 440 rad/s²/A 预测运动，三重极点从 25 Hz 过渡到 65 Hz，过渡速度为 0.5 rad/s。motor.cpp 把扰动折回 q 轴，按固定增益 0.65 反向补偿，限于 ±0.24 A。精确零请求立即撤销注入。见[电机控制](motor-control.md)。

## 布局与时限

[realtime.lf](../firmware/main/realtime.lf) 将 motor、sensor、balance 目标文件及指定数学函数映射到内部存储器，单独映射 GPTimer 的 gptimer_set_alarm_action。ADC 换算表和正弦表驻留 DRAM。策略推理和只读权重通过 Flash 映射访问，历史在内部 RAM。改文件名时要同步检查链接映射和 ELF 符号。

Core 1 持续轮询，MCPWM 中断检查任务心跳（3 ms）、母线更新（5 ms）、有效 ADC（1 ms）和已生效电压命令的样本年龄（1.2 ms）。控制任务使用 1.5 ms 编码器时限和 20 ms IMU、命令时限。短时数据迟到且上一条控制与 IMU 仍有效时保持上一有效命令。硬件故障锁存后两组 PWM 强制低电平，需排除原因并重启。
