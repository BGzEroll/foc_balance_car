# 构建、烧录和使用

## 构建

使用 ESP-IDF 6.1.1 和配套的 ESP32-S3 工具链。加载 ESP-IDF 的 `export.sh` 或在已初始化的 ESP-IDF 终端中，从仓库根目录运行以下命令。

```bash
idf.py -C firmware build
idf.py -C firmware size
```

工程固定目标为 esp32s3。[sdkconfig.defaults](../firmware/sdkconfig.defaults) 给出正式配置，包括 240 MHz、性能优化、DIO 80 MHz、2 MB 镜像布局、16/32 KiB 指令与数据缓存、1 kHz FreeRTOS 节拍及 NimBLE 单连接。Core 1 持续轮询，保留 Core 0 空闲任务看门狗并由 MCPWM 检查 Core 1 电机任务心跳。

首次配置自动生成 `firmware/sdkconfig`。如曾手动修改本地配置，要恢复仓库默认值，先备份该文件并将它移出工程，再运行 `idf.py -C firmware fullclean build`。编译固件不依赖模型、MATLAB 或控制器计算脚本。

## 指定手柄

固件只连接 [board.h](../firmware/main/board.h) 的 `gamepad_address`。当前 Xbox BLE 地址为 `FC:0B:58:01:99:76`，按 NimBLE 低字节在前写作 `{0x76, 0x99, 0x01, 0x58, 0x0B, 0xFC}`。更换同协议手柄时，按此顺序填写实际 BLE 地址，重新构建并烧录。首次连接时让手柄进入配对广播，后续开启手柄即可自动扫描和连接。完成 HID 通知订阅时会输出 `Xbox connected`。

## 烧录与上电标定

把小车放在平整地面上，以支撑板和双轮着地。留出前后活动空间，避免线缆绷紧或卷入轮胎。复位后两轮会依次转动，保持车体静止，不要阻挡轮子。将下面的设备名换成实际串口。

```bash
idf.py -C firmware -p /dev/ttyACM0 flash
```

上电先测电流零偏和陀螺仪零偏，再依次进行两轮方向辨识和电角度校准。正常约 18–20 s 完成。接入串口监视器可能再次触发复位，若要查看启动信息，可直接使用 `flash monitor`。出现 `Motors aligned, ready` 表示两侧已有有效闭环采样。此时保持零电流待机。

## 操作

- 摇杆回中，短按 RB。车轮会先向支撑方向滚动，车体直立后自动制动并保持平衡。
- 左摇杆上下控制前后，右摇杆左右控制转向。松杆制动并保持停车位置和目标航向。
- 手柄断连按松杆处理，小车继续平衡。正常停车请在空旷位置按 LB，车体会回落至支撑板。LB 关闭平衡使能，电流环仍在工作。
- 若发生锁存硬件故障，驱动强制关断。检查供电、车轮和传感器连接，排除原因后再复位。维护接线前断开电源。

详细接管与退出条件见[平衡控制](balance-control.md)。
