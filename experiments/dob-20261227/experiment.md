# 本轮台架数据及复现实验

本轮分支从 `17adcac` 开始。台架固定、两轮悬空，供电和硬件未改。除上电自动对齐外，所有激励均由串口明确启动。没有调用地面平衡或起立流程。IMU 数据不引入轮地航向约束。

## 证据层次

1. `data/base.txt` 用上一轮原实验镜像 7ca8ff84… 重新烧录。命令输入见 base.txt，旧版采集器在 ../realtime/run.py。
2. 新台架固件使用原伺服接口，在 PI 求和前提供固定增益开关。辨识信号中只有 CURRENT 和 STEP 在电流环内部注入。其他 LAB 工况均由 Core 0 经 servo::read、servo::publish 和 motor::set_iq。无补偿对照保留三阶观测。
3. 临时调用方仅使用 DIRECT_IQ，不定义 FOC_BENCH，不改变电机和姿态代码。正式模式的动态结论由它补充。无调用方的正式构建只验证初始化、资源、状态和停机。
4. 全幅值测试中的 MAP 将六路强制拉低，用真实主定时器、影子比较寄存器、同步触发和 ADC 转换验证调度，不产生相应电压。STATIC 在相同强制关断状态下暂时将 ADC1 交给扫描例程。它们都要在 ABORT 后执行。MAP 的软件 sample_us 复用为扫描角序号，不计作正常电流指令或锁存延迟。

| 目录 | 固件来源与工作 |
|---|---|
| q1 | 初版，2b618f8 的前身。验证坐标和采集，导出时串口丢字节，未通过校验的末段不进入结果 |
| q2 | 2b618f8，真实求和、CRC 缓冲、增益/限幅/极点、加速度与静止回放 |
| q3 | 2629c22，联合细化、首次完整延迟、关断扫描、实际 2.3–2.8 A 双向运行 |
| q4 | c34963e，独立交错重复、微小请求、零目标保持补偿的反例及命令失联 |
| q5 | c6db112，硬件相位提前及边沿等待、重复扫描与 ADC 直方图 |
| q6 | 同 q5，三组参数、七档双向机械速度及 b0 对照 |
| q7 | af1de67，延迟、等峰值/等 RMS、空间阶次和极低速整圈 |
| irqtest | af1de67 的临界区插桩构建，由 jitter.py 导出，仅作归因 |
| q8 | 同 q7，独立回归、扫频、上层算力、保护 |
| q9 | f7181ba，Core 0 定时器转发通知的复测 |
| q10 | 17ee42c，报警函数移入 IRAM、独立干净构建和最终时序，正式版和 caller 同源 |

测量在阶段提交前进行。git describe 可能包含前一提交和 dirty 后缀，身份以 log.txt 的 BOOT / RESET 镜像 SHA256 和 IDENT 内 ELF SHA256 为准。主机在发送激励前对比本地 ELF 摘要，烧录由 esptool 校验。源码提交不保证复现时间戳、路径和版本字段。

## 构建与测试

加载 ESP-IDF 6.1.1 的 export.sh，仓库根目录运行。目标 ESP32-S3，240 MHz、FreeRTOS 1 kHz，其他配置继承前期归档。台架仅改变控制台波特率，TX43、RX44 仍是板载 UART0。不要并开串口监视器。串口复位会执行标定，测试前确认车轮悬空。

```bash
lab=experiments/dob-20261227
out=$(mktemp -d)
for name in default direct bench; do
    cp experiments/lqi-tune-20261206/build-sdkconfig "$out/$name.cfg"
    opts=()
    if [ "$name" = direct ]; then opts=(-D DIRECT_IQ=ON); fi
    if [ "$name" = bench ]; then
        python "$lab/config.py" "$out/$name.cfg"
        opts=(-D FOC_BENCH=ON)
    fi
    idf.py -C esp32/balance_car -B "$out/$name" -D SDKCONFIG="$out/$name.cfg" "${opts[@]}" build size size-components
done
(cd "$out/bench" && python -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 921600 write-flash @flash_args)
python -c "import sys;sys.path.insert(0,'$lab'); from series import internal;print(*internal(),sep='\\n')" > "$out/lab.job"
python "$lab/bench.py" newrun "$out/bench" "$out/lab.job"
```

用 pyserial、numpy、scipy、matplotlib、中文字体。bench.py 支持 --port 及 --resets，默认识别 1a86:55d3。job 文件模式结束时自动 STOP 和 ABORT，并打印 OUTPUT 回读。目录模式按文件名顺序执行 *.job，完成后改名 *.done，写入 quit 后收尾。已存在的标签保留，不重复激励。可串行追加批次，先落临时文件再改名。正式构建烧录后用 formal.py default 或 direct 加对应构建目录。caller.py 将指定提交导出到全新的临时目录，仅往 console.cpp 插入 caller.inc，再按 direct 配置编译，用 formal.py caller 加其构建目录。

原始 log.txt 里的 `> ` 行记录实发命令。若串口临时漏字节，FETCH 会重读原先缓冲并用 CRC32 核对，原始波形没有重跑。q8 有一段旧参数 STEP 文本丢行，保留原文、不拼接，q9 重新整段取得。q9 先验证断更看门狗，锁存首故障 11 后再发 ABORT 不会改写首故障，MAP 的专用关断条件因而拒绝该轮扫描。q10 另开机先 ABORT 再做关断态复测。自动分析使用完整 NPZ 的 meta 和数组；核心计数还保留在 log.txt。

## 协议与量纲

- DOB 顺序为固定比例、补偿上限 A、静止与运动极点 Hz、过渡速度 rad/s、b0。配置由电机任务在试验间隙接收。默认台架 K=0，正式直接模式编译时去掉注入。
- LAB 依次为波形号、左和右幅值、频率、总时长 ms、FOC 抽取倍数、上层 Hz、标称计算 µs、工作集 KiB、DRAM/混合模式。无曲线采集时抽取倍数为 0，硬件统计仍逐周期。0 正弦，1 短脉冲，2 方波，3 三角，4 位置斜坡，5 斜坡换向，6 九档正反阶跃，7 上升电流斜坡，9 逐编码器，10 微小非零尾段，11 每周期翻转命令并追踪，13 仅实验的零目标连续补偿，14 原码直方图，15 与姿态任务同步的命令追踪，16 长间隔定幅脉冲。
- l/r 数组的 us 为 ADC 软件时刻相对试验起点的有符号 32 位微秒差，首点可能在记录开启前几十微秒；age 为 ADC 减编码器收取的有符号 16 位差。raw 为保留的 12 bit 编码器码值，解包后乘 IDENT 中方向和 2π/4096。a、b、bus 是 ADC 码，phase、da、db 是 80 MHz tick。req、dist、comp、ref、iq、id 为 mA，vd、vq 为 mV，speed 为 rad/s。dist 是 d_hat/b0，未裁剪补偿为 −K × dist；dq 电压是矢量限幅后值。方向相关的 q 分量已转为车体正向，d 轴按电机坐标。
- 长段 Tiny 的编码器时刻为样本序号 × 抽取倍数 × 100 µs + dt。req 是 8 mA/码，comp 是 4 mA/码，iq 为 mA。没有记录的量用空值表示，不能把估计速度补作原始数据。e 是每次编码器收取的原码、时间、实际电流输入、速度与扰动，按编码器坐标。path 是 MCU 上电微秒戳的低 32 位，记录同一命令两轮的采纳、计算、写入、推算锁存及实测首次穿越。hist 保存全部码分布，每轮额外记录前 256 个偏差事件，超过容量仍保留事件总数。
- RT 原有字段含义见 ../realtime/reproduce.md。新 COST 为采样 ISR 体周期、观测更新周期、更新次数、相位最小和最大有符号误差 tick。DIAG 为有事务完成的 poll 周期和同组零点/采样同时待处理中断数。PHSTAT 为 2048 次独立查询的最小、最大、总和及分布。TIMING 仍输出 4 µs 桶下界或 0.1 µs 项，最大值单独记录。没有外部示波器，所有锁存均依据 TEZ 事件与相位回推。

## 数据和复算

用 Python 3.13、pyserial、numpy、scipy、matplotlib 和 Noto Sans CJK SC。以下命令只读取归档，不打开设备。

```bash
cd experiments/dob-20261227
for script in metrics aggregate summary latency adc histogram frequency window replay inertia spatial totals plots; do
    python "$script.py" || exit 1
done
python search.py q2 /tmp/dob-limits.job
python audit.py
```

- series.py 给出首筛、极点、位置、反转、七档速度、极低速整圈、命令时序和独立回归等序列。运行 `python series.py` 打印第一轮固定观测器增益扫描。`search.py q2` 对同一阶段原始数据评分，自动把前两名写成下一轮限幅任务。后续由不同物理量的权衡选取小范围联合实验，未跨阶段滥用同一分数。
- metrics.py 负责时间差与原码解包、运动与脉冲测量；aggregate.py 匹配实测电流并汇总硬件与相位。summary.py 细分正反向、码间隔和零点；latency.py 校验连续序号与两侧请求。全幅极限看 window.py、adc.py 和 histogram.py。frequency.py 对扫频按实际非均匀时间的正规方程复算。spatial.py 只离线分析，未生成固件表。
- [totals.csv](totals.csv) 的 timed 是有完整 RT 行的带电观测窗口，按固件时钟累加。排除关断态 STATIC 与 MAP 的时间和伪锁存标识。stored 是完整 NPZ 段数，另含这些关断试验。q1 的一次损坏传输仅在日志中保留。q8 的不完整文本阶跃不会参与拟合。[audit.py](audit.py) 检查 NPZ 内 CRC、日志身份对应、目标序号与配对、汇总表结构以及最终组实际计数。
- 归档的默认、直接、临时调用方、q10 使用 `17ee42c` 代码。间接测试构建和早期固件的对应关系由各目录的 BOOT/IDENT 和 [layout.csv](layout.csv) 记录。不要将台架 UART 配置写回生产 sdkconfig。
