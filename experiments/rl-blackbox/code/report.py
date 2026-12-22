import csv,json
from pathlib import Path
import numpy as np
from analyze import ROOT,RUN,read

def table(cols,rows):
    return "\n".join(["| "+" | ".join(cols)+" |","| "+" | ".join(["---"]*len(cols))+" |",
                      *("| "+" | ".join(map(str,r))+" |" for r in rows)])
def f(r,k,n=2):
    return f"{float(r[k]):.{n}f}" if r and np.isfinite(float(r[k])) else "—"

rows={r["method"]:r for r in read(RUN/"method_summary.csv")}
cases={(r["method"],r["case"]):r for r in read(RUN/"case_summary.csv")}
training=read(RUN/"training_summary.csv")
hardware=read(RUN/"S3_performance.csv")
shadow=json.loads((RUN/"shadow_summary.json").read_text())
manifest=json.loads((RUN/"deliverables.json").read_text())
actuator=json.loads((RUN/"actuator_identification.json").read_text())
gpu=[]
gpu_file=RUN/"wsl-gpu.csv"
if gpu_file.exists():
    for r in list(csv.reader(gpu_file.open()))[1:]:
        try:gpu.append([float(r[i].split()[0]) for i in (1,2,3)])
        except (IndexError,ValueError):continue
if gpu:
    g=np.array(gpu)
    gpu_text=f"训练期间 NVML 全卡采样 {len(g)} 点，利用率 P50 / P95 为 {np.median(g[:,0]):.0f}% / {np.percentile(g[:,0],95):.0f}%，显存峰值 {g[:,1].max():.0f} MiB，温度峰值 {g[:,2].max():.1f} °C。包含桌面和并发进程。"
else:gpu_text=""
train_steps=sum(int(r["steps"]) for r in training)
episodes=len(read(RUN/"episodes_all.csv"))
method_names=["LQI_dob_v2","LQI_nodob_v2","raw128_s202_v2","teacher128_s303_v2",
"dr256_s404_v2","gru64_s505_v2","adaptive_s707_v2","agile_s606_v2","terrain_s808_v2","terrain_s909_v2",
"terrain_last_v2","student32_v2","student64_v2"]
def method(m):
    a=rows[m]
    return [m,f'{a["survived"]}/{a["trials"]}',f'{a["passed"]}/{a["trials"]}',
            *[f(a,k,3) for k in ("speed_rmse_m_s","yaw_rmse_rad_s","pitch_rms_deg","wheel_current_peak_A","current_squared_integral")]]
parts=[f"""# ZD2808 平衡车纯黑箱 Iq Actor 研发报告

**纯神经网络已经在真实 ESP32-S3 上独立计算左右 Iq，并闭环控制了三维虚拟平衡车。** 在修正后的相同三维模型上，学习策略降低了快速反拨与联合操控的速度误差和整体俯仰波动。原 LQI 在全工况通过率、偏航、未知坡面和大姿态恢复的总体成绩上占优，当前权重不宜直接承担实车自由行驶。

视频时长 6 分 17 秒。

本轮基准为项目 main 的 `9a45bf766a9fcf7d1fd52717cf701b61615f764a`。实验分支为 `codex/test-rl-blackbox`。模型、训练、LQI 对照、HIL 和视频均独立归档。累计 **{train_steps:,} 个 PPO 环境步**与 **{episodes:,} 段评估**，训练计数内含有缺陷初版的诊断步数。本轮未对实车电机下发非零输出。

## 1 · 实际控制器与公平基准

- 主分支为 200 Hz LQI。纵向状态和偏航状态共六量，另有两个积分。上层包含 75 ms 指令状态、200 ms 有界超前、位置和航向参考、松杆停车点锁定、共差电流优先分配，以及抗饱和积分。实际电流环目标约 400 Hz 带宽。机械 DOB 在电流环指令路径中额外加每轮最多 ±0.35 A。Actor 实验构建移除这项机械电流修正，保留电气域 FOC 和已有硬件故障路径。
- 对照直接编译原 `balance_control.cpp` 的 update 和 advance_manual_reference。在修正后的相同接触模型、初态、原始指令、当前观测延迟及同样的 ±4 A 指令界内，与启用或关闭 DOB 的 LQI 比较。模拟 DOB 直接使用项目 encoder DOB 方程和 -0.25 补偿系数，以仿真中可用的采样节奏运行。真实底层调度差异依然存在。原项目 C++ 线性测试通过。SciPy 复算项目 MATLAB 标称 LQI，八个增益和生产头最大差 **4.31e−8**，另用已知载荷的质量与质心重求增益。
- 原仓实车档案显示 0.16 m/s 脉冲的半幅响应约 200 ms、0.5 Hz 速度误差约 0.02059 m/s。这里保留其为历史实车参考。下表是更快的指令与其他组合条件下的三维仿真，不能把两个数据域的 RMS 做直接优劣对比。原模型、Simscape、档案和辨识分别有独立入口。
""",
f"""## 2 · 三维对象、执行器和模型审计

- 复用项目基座和双轮的三刚体、实测质量及 CAD 惯量。整车 402.5 g、车身 277.1 g、每侧旋转组 62.7 g，轮半径 32.5 mm，轮距 132.5364 mm。姿态及轮地接触以 1 ms 数值步进，主要控制拍为 5 ms，Actor 使用轮编码器里程估计与延迟的 200 Hz 姿态观测。速度与地面接触引起的打滑以模拟真实车速评分。实际 Actor 不读取这些真值。
- 当前模型 Kt 由标称 700 rpm/V 估算，单轮电流限制 ±4 A。加入一拍命令滞后、一阶电流低通、母线变化、速度相关电压余量和左右编码器观测。有效 q 轴历史扫频拟合得到内环时间常数中位约 **{1000*actuator['tau_median_s']:.3f} ms**，相位附加延迟约 **{1000*actuator['delay_median_s']:.3f} ms**。用该历史拟合做了独立的区间平均电流敏感性测试。名义主表仍使用较保守的 1.1 ms 简化内环与一拍控制运输假设。没有把 USB/IP 往返计入物理执行器延迟。
- 地形实装为有碰撞的坡面、连续小凸起、接缝、低附着地面、平台与组合赛道，另有物理外力。早期修正了把前向轮速误乘世界航向的错误。随后发现地面和轮胎的摩擦优先级使旧低附着用例失真，且旧坡面故意式初始高度比贴地姿态高约 13 mm。通过接触求解器检查实际摩擦 **0.26**，把 5° 坡面贴地起始高度改为约 **32.524 mm**。旧版记录继续保留，其中 HIL 坡面旧验证明确标为含落地冲击。权威表全部使用修正后的地形。
- 按档案数据更新模型假设，未取得新的带电转矩阶跃。实际只有一个 USB/IP 控制板导出，当前应用串口报告 FOC ready=0。传感器和 SPI Flash 可访问，电机启动条件未验证，按授权边界跳过主动台架转动。这样仍可独立完成真实传感器影子和完全无 PWM 的 HIL。
""",
f"""## 3 · 黑箱部署路径与训练

部署接口为 IMU / 编码器 / 电流 / 母线电压 → 固定单位与归一化 → Actor → 左右电机目标 Iq。原始前进与转向命令进入网络。对位置、航向任务保留用户目标语义。Actor 路径没有 LQI、参考整形、速度或姿态级联、前馈、抗积分饱和、停车控制器或主动 DOB 电流注入。硬件电流上限、超时、估计器、手柄停机和直立使能继续有效。候选构建仅允许已有直立使能，支撑姿态起立单独在仿真测极限。

比较了从头训练的普通与有历史的 MLP、LQI 示范后逐渐撤除锚定、256 节点变体、有限历史 GRU、RMA 类辅助估计的 MLP、速度重权重，以及质量和地形随机化。RMA 类分支用历史预测动力学上下文，辅助目标来自训练模拟器；最终 Actor 计算时只读历史。纯 MAP 输出使用 tanh 压缩到真实当前硬限。采用 PPO、对同一样本重算变换后的概率、目标 KL、优势归一、物理时间尺度的折扣和 GAE；失稳 bootstrap 为零，时间截断用终态值。检查点包含优化器与随机状态，恢复时重新生成并行环境。

累计 PPO 样本 **{train_steps:,}**。停止有里程计坐标缺陷的初版训练后，以独立验证种子选择检查点。环境步不等于通过的动作。不同模型保留完整评估，地形策略另有相同设定不同随机种子的复跑。采用真实 MuJoCo Warp 物理，而非 CPU 环境串行执行。与 MuJoCo CPU 对同控制的 125 ms 回归，广义位置最大差约 1.2e−7。GPU 峰值物理吞吐为约 194 万控制样本/s（2048 世界，每拍五次 1 ms 物理步），包含网络训练以表内实测为准。{gpu_text}

""",
table(["JIT/学习运行","环境步","壁钟 s","中位更新步/s","Torch 预留 MiB","验证完成率","Critic 末次 EV"],
      [[r["run"],r["steps"],f(r,"wall_s",1),f(r,"median_update_sps",0),
        f(r,"peak_reserved_MiB",0),f(r,"validation_completion"),f(r,"critic_final_EV",3)] for r in training]),
"""
## 4 · 三维结果

原始任务通过要求完成全时长，速度 RMS < 0.14 m/s、偏航角速度 RMS < 0.70 rad/s，最终航向误差绝对值 < 0.60 rad。所有试验算入通过/失败。连续指标只在完成轨迹内统计，失败时间和原始段单独保留。模型之间的总体 RMS 因完成集合不同不能单独排序。
""",
table(["方法","存活","通过","速度 RMS m/s","偏航 RMS rad/s","俯仰 RMS °","峰值电流均值 A","Iq² 积分 A²·s"],
      [method(m) for m in method_names if m in rows]),
"""

- 基线全套完成 152/160、通过 96/160。具有 48 输入的 raw128 达到 128/160、72/160。快速反拨的速度 RMS 约 **0.364 → 0.261 m/s**，联合动态约 **0.364 → 0.258 m/s**，两者仍未通过该难度的速度门槛。raw128 的整体完成轨迹俯仰 RMS 约 **2.83°**，对应默认 LQI **7.48°**；偏航误差约 **0.237 对 0.055 rad/s**。
- 未知载荷在本测试与每 0.48 s 反拨叠加。传统针对已知新质量重求八个增益后仍完成 8/8、通过 0/8，原 LQI 在这个跟踪门槛也处于边界。再用较温和的静止、阶跃和复合载荷子集验证，原 LQI 与配平重整定均通过 16/24。已知载荷的配平与重整定将平均位置 RMS 从 145 mm 降到 34 mm。同一 RL Actor 完成 24/24，但这 24 条均未通过跟踪门槛。坡面上某些 GRU 能保持，纯 raw MLP 及地形续训的验证最优检查点仍有失败。地形训练使用更温和的正负坡和较高摩擦，5° 与 0.26 摩擦仍为留出值。同一次 s808 的末次检查点在 PC 上将 5° 坡面从 0/8 改善到 8/8，高延迟完成数也从 0/8 到 8/8，整体跟踪通过仍为 72/160。该结果暴露出仅靠名义验证集选优会漏掉地形收益。s909 的末次检查点也完成 144/160，任务通过 64/160，说明改善集中于保持有效状态，而完成跟踪目标仍有代价。两次运行均保留名义验证选优和末次检查点。
- 大速度、激烈复合和低延迟边界不能由单条稳定轨迹推断。40 s 持续扰动下，部分策略 3/3 存活但 0/3 通过。支撑姿态极限试验未获得可靠的统一 Actor 自动起立。部署构建只开放已有直立检查路径。
- 32/64 节点学生的行为蒸馏输入没有历史。它们降低运行成本，但丢失部分原有扰动能力。更大的网络没有自动在所有工况占优。GRU 在部分坡面场景提供了正面证据，辅助潜量分支没有提高全局任务通过率。该轮各容量、奖励及课程并非一个变量的严格消融。
""",
"""
## 5 · 真机 S3、锁步 HIL 与影子运行

USB/IP 实际连接的控制板为 ESP32-S3 v0.2，40 MHz 晶振，Flash 探测为 8 MB，原 bootloader 发布的应用布局为 2 MB。完整读取该 2 MB 布局备份，保留本地私有文件及校验值，避免将 NVS 放进分支。RAM HIL 用 UART/序号/CRC 和历史重置协议，只包含推理与串口模块。连接保持在同一个串口文件，避免 USB CDC 重开时控制线重启固件。WSL 通过 SSH 隧道在本机 USB/IP 控制链路上与设备锁步。PC 计算是逐帧数值证人，MuJoCo 动作来自 S3 实物。

""",
table(["测试","内核","样本数","均值 µs","P50","P95","P99","P99.9","实测最大 µs","往返 P50 ms","往返 P99 ms","最大归一误差"],
    [[r["run"],r["kernel"],r["n"],*[f(r,k) for k in ("mean_us","p50_us","p95_us","p99_us","p999_us","max_us")],
      f'{float(r["rtt_median_us"])/1000:.2f}',f'{float(r["rtt_p99_us"])/1000:.2f}',f'{float(r["max_error"]):.2e}'] for r in hardware]),
f"""

- raw128 的实物 HIL 完成 7/8 条、通过 5/8；坡面含旧版落地条件的记录约 0.995 s 越界。学生 4/4 完成、3/4 通过。修正地形后的 terrain128 在 S3 上完成 5/6 条、通过 2/6，贴地开始的 5° 坡面在名义验证优选版仍越界。针对末次检查点的后续 HIL 在贴地 5° 坡面、局部低附着和综合赛道工况均持续完成 8 s。坡面速度 RMSE 0.138 m/s，说明后期策略获得了早期部署权重所缺乏的该工况生存能力。综合赛道单次的最远 X 约 0.742 m，低附着段从 1.03 m 开始，未走完全程。单独的低附着测试从 μ=0.26 地面开始。赛道进度另计，命令通过门槛不能代替穿越验收。原始波形和失败片段均保留。
- 注入丢失请求发生一次重试，重复序号返回原动作并且没有再次推进史缓冲。所有 HIL 支持旧/新历史一致性校验。推理实际在 240 MHz 单核上计时。RTT 中位约 11–13 ms，因此锁步具备数值与闭环真实性，整条链路尚未达到实时 200 Hz。
- 真实板载 IMU 和两个 AS5600 都通过地址探测。只链接传感器与 Actor 的 RAM 影子程序采到 **{shadow["samples"]}** 帧，采样 **{shadow["frequency_Hz"]:.3f} Hz**，IMU 周期 P99 **{shadow["dt_p99_us"]:.0f} µs**，推理 P99 **{shadow["infer_p99_us"]:.0f} µs**，姿态计算、观测整理到推理合计 P99 **{shadow["task_p99_us"]:.0f} µs**。电流反馈输入固定零、母线输入使用停机电压，预测输出仅记录。影子镜像没有链接 PWM 或电机驱动。真实 FOC 和 Actor 并发未运行。
- 实车完整实验固件已编译，开启 `BALANCE_EXPERIMENT_ACTOR` 时，直接从传感器整理观测并计算左右目标电流。在原有直立、估计、故障状态与物理限幅路径内可使用；未将它写入台架车，也未做主动电机点动。结束复位到原 Flash，回读 STOP 与 STATUS 证实 active=0 后释放 USB/IP。

## 6 · 计算资源、频率与部署成本

GPU 渲染和训练均实测。训练后端为 RTX 5060 Ti 上的 CUDA，视频 OpenGL 驱动显示 D3D12 (NVIDIA GeForce RTX 5060 Ti)。视频输出 2560 × 1440、30 FPS，三维视窗以 15 Hz 更新，字幕和信号覆盖层以 30 FPS 更新。显存数据和并发日志已归档。S3 计时表给出热 RAM 与已执行样本的尾部，未测量映射 Flash/PSRAM 放置、冷缓存和严格 WCET。FP32 四累加器提高了这两个网络的速度；本轮未以未经校准的 INT8 预测实际速度。

16→64→64→2 学生权重约 21 KiB FP32。HIL 串口将推理和包发送解耦，实际控制端无需等待这条链路。200 Hz 观察 P99 表明当前小网络还留有较多片内计算时间。500/1000 Hz 对照各存活 20/25、通过 10/25，速度 RMS 分别约 0.1573 和 0.1574 m/s。在该子集提高推理频率的收益未显示，实际 IMU 仍只能提供 200 Hz 新观测。频率选择建议沿用 200 Hz，直至在实际 FOC 并发和真实传感器数据下重新测过端到端时序。

## 7 · 开发复杂度及后续路线

部署中删掉了增益表、积分切换、速度超前补偿、停车状态分配和运动域 DOB 电流路径。保留下层电机、电气环和硬件保护。改变硬件后，传统 LQI 可用已知参数重算两组 DARE，真实整定仍取决于现场负载和补偿。目前神经网络的训练、观测定义、任务分布、导出及压力回归须一起维护。相同权重未能免整定覆盖所有坡面与载荷，暂时无法承诺整体开发耗时少于现有控制方案。

建议把 64 节点模型留作可部署的 HIL/影子候选，继续用 128 节点和短历史做高动态研究。优先校准施加电流到地面速度、速度相关力矩裕量、坡面与轮滑的耦合观察，再训练在松杆、高速反拨与强制动之间切换的单策略。用本轮锁步轨迹回归板端符号、单位、数值和时间，再评估实际 FOC 并发。现有 LQI 是对照和基准，纯 Actor 的候选价值继续由独立结果决定。

## 8 · 文件和复现

- [三维对照视频](videos/FOC平衡车纯Actor三维对照.mp4) · [视频生成清单](videos/FOC平衡车纯Actor三维对照.json) · [动作曲线](data/对照曲线.pdf)
- [逐轨迹指标](data/episodes_all.csv) · [赛道空间进度](data/course_progress.csv) · [按工况](data/case_summary.csv) · [模型与训练吞吐](data/training_summary.csv) · [S3 实测时延](data/S3_performance.csv)
- [轻量权重和固件](deployment/) · [哈希与精确储存位置](SHA256SUMS.txt) · [复现](README.md)
"""]
(ROOT/"runs/实验报告.md").write_text("\n".join(parts),encoding="utf-8")
