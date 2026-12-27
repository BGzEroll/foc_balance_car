# MATLAB 仿真工程

本目录的六状态 LQR、级联 PID 和单电机 FOC 用于独立仿真。实车控制器的设计参数见 [LQI](../../control/lqi/README.md)。

| 目录或文件 | 用途 | 从哪里开始 |
|---|---|---|
| `../../control/lqr/` | 修改机械参数、Q/R、采样周期，计算六状态离散LQR增益 | 打开 `../../control/lqr/calculate_lqr.m`，修改顶部参数后点“运行” |
| `balance/` | 原始3D模型、LQR/PID选择面板、模型构建和报告代码 | 打开 `balance/launch_balance_panel.m`，点“运行” |
| `foc/` | ZD2808电流环、平均逆变器、电机台架及四种工况 | 打开 `foc/launch_foc_demo.m`，点“运行” |
| `results/` | 已生成的曲线、轨迹、仿真数据和验证报告 | 七个工况见 `results/suite/` |
| `.cache/` | 可重新生成的Simulink缓存和代码生成文件 | 一般不用打开 |
| `.matlab_prefs/` | 本机MATLAB配置 | 一般不用打开 |
| `balance_setup.m` | 自动添加本工程路径、固定缓存位置 | 命令行使用前可运行一次 |

计算入口与仿真共用同一套参数：`calculate_lqr.m`。它不依赖Simulink，只需要MATLAB及Control System Toolbox。命令窗口运行 `d=calculate_lqr` 可取得K、A/B、离散模型等；不带输出参数运行时会直接打印K。

更改计算入口中的质量、惯量，是更改控制器设计时使用的参数；3D仿真被控对象的实体参数仍来自原URDF。若要模拟硬件质量或惯量实际变化，还需要同步修改URDF并重建3D模型。仅调整Q、R时，无需重建模型，重新运行工况即可使用新K。

从本目录使用命令行：

```matlab
balance_setup
calculate_lqr
run_balance_case('turn')
run_balance_case('turn',true,[],'pid') % 改用级联PID
run_balance_case('slope_hold',true,6,'pid_current',1,'slope') % PID输出iq，单轮上限6A
```

前进方向约定：USB口一侧为后，远离USB口为前；仿真车体+X向前、+Y向左、+Z向上。

PID增益集中在`balance/pid_balance_parameters.m`，不需先输入Kt才能整定。面板可设置左右“实际/指令转矩增益”检查电机标定误差；实机输出改成电流指令时需要按实际执行尺度重新整定，不能照抄仿真N·m参数。详见`balance/PID控制说明.md`。

新增面板选项“PID：目标电流输出”，先将原增益换算为A制，再以理想电流跟踪和暂估Kt驱动同一3D机械模型。标称Kt约0.011814Nm/A来自700KV假设，并非根据作者PID反推出的实测值；核对细节见[电流接口与作者源码核对](balance/电流接口与作者源码核对.md)。电流模式的入口第三个参数单位为A，默认6A；原LQR/PID转矩模式仍为Nm。

坡道新增“明显坡道”和“坡中停车”工况，默认12°、高约12.8cm。选中后使用“坡道整定”；7～19秒在斜面中段停车，再继续驶出。参数在`balance/balance_terrain_parameters.m`，结果与对比曲线在`results/suite/slope/`。运行`run_slope_comparison`可重做两种控制器的同坡对比；它会如实保留控制失败，不把未倒地当成定位成功。

进一步说明：[LQR参数计算](../../control/lqr/README.md)、[3D仿真](balance/README.md)、[面板操作](balance/演示面板使用说明.md)。
