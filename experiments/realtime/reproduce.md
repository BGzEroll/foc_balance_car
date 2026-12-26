# 构建、复测与证据索引

## 版本与条件

从仓库根目录运行。ESP-IDF v6.1.1，先加载该安装的 export.sh。使用归档的 [实际 sdkconfig](../lqi-tune-20261206/build-sdkconfig)，保留仓库旧 sdkconfig。下列命令为不同配置分别创建全新目录。编译时间、路径和 Git 版本字符串会影响二进制哈希。[布局清单](summary/layout.csv) 记录了本轮实际上板的 SHA256。主程序代码版本为 `fc7a924`，构建在阶段提交前完成。

```bash
out=$(mktemp -d)
for name in default direct bench; do
    cp experiments/lqi-tune-20261206/build-sdkconfig "$out/$name.cfg"
    opts=()
    case "$name" in
        direct) opts=(-D DIRECT_IQ=ON) ;;
        bench) opts=(-D FOC_BENCH=ON) ;;
    esac
    idf.py -C esp32/balance_car -B "$out/$name" \
        -D SDKCONFIG="$out/$name.cfg" "${opts[@]}" build size size-components
done
python experiments/realtime/layout.py default="$out/default/balance_car.elf" \
    direct="$out/direct/balance_car.elf" bench="$out/bench/balance_car.elf"
```

默认固件沿用 LQI、上电标定和手柄。直接构建上电只运行估计与电流闭环，`STATE` 输出状态有效位、发布和 IMU 时间、两轮 Iq、轮速及母线。两种正式构建都可用 `STATUS`、`PAD`、`RES`、`STOP`、`ABORT` 和 `OUTPUT`。直接模式的 STATUS 中整车控制字段未启用，用 STATE 或 C++ API 获取真实观测量。实验版无需任何地面控制命令。

## 空载台架

烧录和串口重置都会开始原有的双轮对齐，运行以下实验需要车体固定、两轮悬空。使用 pyserial 和独占串口，同一时间只运行一个采集进程。首次开机约 18–20 秒后 ready。主机自动识别仅有的一只 1a86:55d3，存在多个时用 `--port`。固件日志为 115200，烧录为 921600。

```bash
port=/dev/ttyACM0
lab=experiments/realtime
(cd "$out/bench" && python -m esptool --chip esp32s3 -p "$port" -b 921600 write-flash @flash_args)
python "$lab/run.py" "$lab/final.txt" "$out/final.txt" "$out/bench/balance_car.bin" --port "$port" --telemetry 30
python "$lab/run.py" "$lab/verified.txt" "$out/verified.txt" "$out/bench/balance_car.bin" --port "$port" --telemetry 45
```

测试结束脚本撤销目标。需要关断所有驱动时发 `ABORT`，随后 `OUTPUT` 应报告 `forced_low=1`。再次上电会恢复标定。还原默认版用上面同一烧录命令把工作目录改为 `$out/default`。默认 LQI、直接 Iq 和实验版不共用构建缓存。蓝牙保留原配对数据。本轮因无手柄在线未测实际链路。冷启动曾打印 NimBLE 本地 IRK 持久化 rc=27/17，未清除 NVS；断电重连及配对状态没有结论。USB/IP 曾有一次烧录后串口静默，重挂对应设备即恢复。另一次两进程争用中断了 quality 最后一段，由 compare 的整套重测覆盖。

`run.py` 第一参数也支持 `quality`、`budget`、`memory`、`imu` 或自定义命令文件。文件不覆盖旧数据。串口采集不打印实时每样本信息。旧采集器将读超时设为 50 ms，因此 final、regression、telemetry 和 phase 等记录中的遥测参数仅表示请求设置。补测使用 select 等待下次发包或输入，并在 [verified](data/verified.txt) 写实际计数。首行 SHA256 由主机对提供的 bin 计算，并非设备签名。烧录另有 esptool 的写入校验。

| 命令 | 含义 |
|---|---|
| MODE dec mode pred | dec=1/2 对应每轮 10/5 kHz。mode bit0 为共同平移、bit1 为动态顺序。pred=0/1/2 对应不预测、仅采样、独立反 Park |
| PHASE ticks | 触发下界，80 tick/µs，最终 1600。提前组小于 2080 时平移上界取触发值减 160 |
| PI dl dr ql qr | 各电机 d/q 的 Kp、Ki 相对原始值同倍缩放，正式版固定 1.4 |
| CURRENT D 或 CURRENT Q | 25–650 Hz 分档扫频，电流环内部 0.22 A 激励 |
| STEP / PROFILE | 0、+0.5、−0.5、0 A 短序列，或只开 CCOUNT 的 2 秒处理耗时 |
| IMU hz dlpf | 当前读取节拍和 DLPF 对照，配置成功后末字段为 0 |
| LOAD hz us kib ms mixed mask A Hz | 上层频率、标称负载、工作集、时长、Flash 模式、轮掩码、正弦幅值与频率。掩码 1 左、2 右、3 双轮，未激励轮仍保持零电流闭环 |

## 历史候选

下表列出重要变体的源码入口，分支没有合并其他实验分支。复测旧固件可在独立临时目录用 `git archive <commit> esp32/balance_car | tar -x -C "$tmp"`，依对应时代的命令工作，不要把现代串口命令发给旧版。

| 提交 | 数据与差异 |
|---|---|
| 9a45bf7 | main。step 使用额外的 reference.patch，临时导出目录下执行 git apply，向 PI 输入插入短阶跃并缓冲 |
| 4e04cb9 | A 的跨核统计和原始 ADC 扫描。串口 TIMING START、TIMING END、RES |
| 575c823 | B 在同核初始化，去掉 dma_test::run 调用，换回 adc::scan。dma2 使用提交内的 DMA 代码。dma 初版为 5 组，测试 2–4 改用分频参数 (15,2,3)、间隔 30，不校正首通道索引 |
| c7136f5 | fast85。fast 失败档将提交相位改为 960、入口区间 7040–7440 tick |
| 2a8b190 | dual。dual5 改 decimation=2，软件同步补偿由 24 改 62 |
| ae3fda0 | probe、load、quality。probe 使用更早的无负载统计子集。保留初次工作量失准记录 |
| 6185ea6 | compare、imu。budget、memory 使用加入阶跃与 IMU 切换前的版本，标定改为 6×128，命令见 run.py |
| 741b43d | character 和 telemetry，额外开启 FOC_CHARACTERIZE=ON。只在输出强制低时执行寄存器扫描和数学对照 |
| c7de31e | regression，第一次 105 秒记录 |
| 09da190 | phase。hybrid 用 hybrid.py 从指定历史 IDF 回调版本生成替换的 sensor.cpp，PWM 初始化仍在 Core 1 |
| e40efb3 / 31e9378 | priority / early，依对应文件复测，抓取 PROFILE 时不能同时开 TIMING |
| fc7a924 | final、verified、release、iq、shutdown。tracebuild 使用 runtime.py 从该提交导出计时变体 |

```bash
python experiments/realtime/runtime.py "$out/trace"
idf.py -C "$out/trace/esp32/balance_car" -B "$out/tracebuild" \
    -D SDKCONFIG="$out/trace/sdkconfig" -D FOC_BENCH=ON build
```

trace 变体启动后分别在 `LOAD 200 3000 16 5000 0 3 .25 4` 前后执行 RES。包含任务运行时间统计及额外 2 KiB 控制台栈，不用于正式堆测量。

## 复算

在安装 numpy、matplotlib 的 Python 环境运行 `python experiments/realtime/analyze.py`。读取 data 内的文本，写出 summary 下的曲线和 CSV。主要记录格式如下。

- TIMING 行依次为样本数、均值、P50、P99、P99.9、P99.99、最大值。原版没有 P99.99。adc10、skew10、irq10、write10、math10 用 0.1 µs。offset 为带 128 偏置的相差 tick。其余用 µs。时长超过末桶的分位只能读下界，最大值独立记录。
- WHEEL 依次记录序号跳过数、最大连续无效数、首个零点/多等 1/2/≥3 周期，最后十列是按 max(A,B) 占空分档的无效/总数。不同事件在统计开闭边界可能差 1。PHASE 三数为下界和两轮覆盖次数。TRACE 首两数是进入过晚分支的次数、最小提交余量 tick，随后是码值改变次数、最大更新间隔及 IMU 累积值。
- SIG 为 n、Id 平方和、Iq 目标误差平方和、Iq 平方和、Iq 和、峰值、最大角速、反序数、平移边界命中数、A 相最小/最大比较值。误差项以外部目标为基准，CURRENT 内部注入时不适合作为扫频误差。RT 为时长 µs、ISR 周期、轮询次数、处理周期、poll 周期。早期 32 bit 周期和不用于长测。
- CURRENT 各行保留拟合所需一二阶和及交叉项。POINT 为轮号、相对时间、内部 PI 目标、Id、Iq、编码器速度。ADC 累积统计见 adc_scan.inc。DMA 为试验号、帧字节、回调数、首末间隔、溢出、顺序不符、读取数、读取延迟和及最大值、10 个相位桶。
- LOAD 原始各列见 [loads.csv](summary/loads.csv) 的表头，最后一列为复算的标称块时间。TELEM 依次为设置频率、状态请求数、收到的状态数、主机观测秒数。中断或故障记录保留，汇总表只输出有完整统计的段。
