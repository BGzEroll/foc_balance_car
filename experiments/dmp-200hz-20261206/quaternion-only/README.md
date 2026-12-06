> 历史试验：这里记录的是误解为“仅四元数、无角速度”的实现与结果。用户已澄清需要 DMP 四元数和角速度；当前实现及结论见上级报告。本文中的“最终”仅指此历史阶段。

# 200 Hz DMP 四元数测试

基于 `main` 的 `9a45bf766a9fcf7d1fd52717cf701b61615f764a`，测试分支 `codex/test-imu-dmp-200hz`。LQI 增益、参考处理、DOB、电流环及 86° 倾角退出阈值不变。

## 实现

- MPU6050 MotionApps 6.12；内部采样与 FIFO 输出均为 200 Hz。FIFO 只有四个大端 Q30 四元数分量，每包 16 字节，不输出原始加速度、陀螺仪或温度。
- DMP 内部使用六轴融合与陀螺仪自动零偏校准。陀螺量程 ±2000°/s、加速度 ±2 g、陀螺 DLPF 98 Hz；安装方向 `diag(-1,-1,+1)`，与原车身坐标一致。
- LQI 仍需要角速度：使用 `conj(q[k-1])*q[k]` 的旋转向量除以 5 ms。处理四元数正负等价；同时收到两包时取最新包，时间间隔按 10 ms 计算。角速度是融合四元数的导数，不能视为原来的原始陀螺仪反馈，可能包含融合修正与额外延迟。
- 删除 ESP32 原 ESKF 和轮速辅助航向零偏观测路径。启动/重启平衡仅重置航向参考，不重启 DMP。
- 右侧 I²C 保持 400 kHz，与 AS5600 共用；异步读取 FIFO 长度后读取 16/32 字节，返回编码器采样。空 FIFO 约 0.5 ms 后再检查。积压超过两包时清空，拒绝把旧数据伪装成新数据；非法四元数丢弃并复位 FIFO。
- 启动先静置预热 8 s，再进入既有电机对齐流程。初始化期间总线配置造成的一次 FIFO 清空计入统计；测试应检查计数是否继续增加。

DMP 镜像来自 [i2cdevlib MotionApps 6.12 固定版本](https://github.com/jrowberg/i2cdevlib/blob/a98805775f5c14b618387742d5ac6ac9c14e215e/Arduino/MPU6050/MPU6050_6Axis_MotionApps612.cpp)，3062 字节，原 MIT 许可保留在 `hw/dmp/firmware.h`。加载镜像与配置补丁均逐段回读比对。配置地址和 FIFO 特性参照 [Motion Driver 6.1 接口](https://os.mbed.com/users/oprospero/code/MotionDriver_6_1/docs/tip/group__DRIVERS.html)。

## 复现

ESP-IDF 6.1.1，复制本目录 `build-sdkconfig` 为 `esp32/balance_car/sdkconfig.local`，按 `esp32/README.md` 构建。最终分支固件哈希见 `firmware-final.sha256`（重新构建与台架实测二进制逐字节一致）；首轮落地版本见 `firmware-initial.sha256`，二进制保留于本机 `local-artifacts/dmp-200hz/`。

```sh
g++ -std=c++17 -O2 -Wall -Wextra -Werror \
  experiments/dmp-200hz-20261206/quaternion-only/check_quaternion.cpp -o /tmp/check-dmp
/tmp/check-dmp
python3 experiments/dmp-200hz-20261206/quaternion-only/analyze.py
```

`capture.py` 沿用既有串口测试采集，增加 `IMU ON` / `IMU OFF`，约 40 Hz 轮询 `DMP`。DMP 本身是 200 Hz，日志不是完整的 200 Hz 原始序列；输出频率按设备时间戳和累计序号计算。动态控制遥测仍约 50 Hz，不能据此声称测得完整高频频谱或精确端到端延迟。打开串口会使当前 USB 转串口设备复位，须在停机状态打开。

`DMP` 字段顺序：`timestamp_us sequence fifo_bytes fifo_resets bad_packets empty_reads dropped_packets norm qw qx qy qz roll pitch yaw wx wy wz`。角度和角速度单位分别为 rad、rad/s；这些 Euler 角是传感器坐标，车身俯仰由既有 `balance::observe` 转换。

## 实测结果

首轮停机静置的 23.20 s 有效窗口：199.921 Hz，FIFO 复位/坏包/丢包均为 0；四元数模长最大误差约 6e-8；派生角速度 X/Y/Z 标准差为 0.00262/0.00151/0.00170 rad/s；航向端点漂移约 0.25°/min。该窗口太短，不代表长期温漂指标。

两次直接沿用 main 起立控制均未成功：首轮接管后出现大幅运动并触发右电机 `ADC_READ`；第二轮诊断记录在约 0.21 rad 俯仰、0.71 m/s 速度接管，随后 1.24 m/s 触发测试运动限速，期间 FIFO 复位/坏包/丢包计数未增加。不能据此确认根因是 DMP 延迟、融合修正还是控制器接管条件。后续台架核对见下文。

`DMP PROBE` 缓存连续 400 个有效样本（约 2 s），采完后才通过串口输出，不以串口轮询替代原生采样。`*-imu.csv` 包含四元数、派生角速度和编码器观测转速；`*-dob.csv` 为既有小电流激励的高频轮侧记录。


台架原生采样共 5 组、2000 点：静止，左轮 ±0.10 A / 右轮 ±0.30 A 双向脉冲，以及左右轮各 0.30 A、40 Hz 正弦激励。各组实际 199.87–199.98 Hz，序号步长始终为 1。40 Hz 激励下 X 轴派生角速度峰值分别为 0.167、0.176 rad/s，未见四元数大幅跳变；缺少独立角速度真值，不能把这些值全部归为传感器噪声。

main 固件同场对照成功完成起立、15 s 保持、25 s 静止记录和 ±0.08 m/s 往返。`main-control.log` / `main-still.csv` / `main-step08.csv` 保留记录；未更改 main 增益。随后测试二阶角速度估计版本：由两个区间平均角速度线性外推到当前采样点，理论上消除简单差分的半拍滞后。该版本通过恒角加速度、丢一帧和四元数正负翻转的主机检查，但实车仍在接管约 40 ms 后达到 1.54 m/s，触发测试运动限速。`rate2-lift-imu.csv` 的 400 点原生采样完整、序号连续，未能证明此补偿有效，因此最终分支保留简单差分实现；该候选二进制和 ELF 留在本机 `local-artifacts/dmp-200hz/rate2.*`，哈希见 `firmware-rate2.sha256`。

## 本轮结论和边界

**200 Hz、仅四元数的数据链路已实现并实测通过；直接接入现有 LQI 的起立/接管未通过。本测试分支不作为 main 的可用替代。** 不能将失败记录写成已完成静止平衡和动态跟随验收，也没有更改 LQI 参数掩盖对照条件。

现有证据排除了记录期间的 FIFO 积压、丢帧和无效四元数，但没有独立角速度真值，不能确定是 DMP 内部融合动态、额外延迟、四元数差分还是原起立接管边界导致失败。main 对照的起立方向与部分失败试验不同，也未做随机化重复试验；结论限于本轮实测，不能宣称 DMP 硬件本身不适合平衡控制。

main 对照：25 s 静止记录后 15 s 的速度 RMS 为 0.77 mm/s，轮侧里程估计峰峰值 0.1 mm（遥测分辨率 0.1 mm，并非外部位移真值）；±0.08 m/s 单次往返速度 RMSE 为 0.02446 m/s、峰值 0.1699 m/s，无限流样本。

实车最终恢复 main 固件，最终状态见 `verification.json`。主机当前仍在 DMP 测试分支，main 分支未改动。
