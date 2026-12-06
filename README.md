# ZD2808 两轮平衡车

FreeCAD工程、分件实测质量和机械参数，以及MATLAB、ROS2、Gazebo、MuJoCo模型。

![整车模型](模型/参数与图片/档案_整车轴测图.png)

当前整车计重402.5g：车身277.1g，两侧旋转组各62.7g。惯性参数来自实测质量与FreeCAD几何分布估算，尚未通过实物惯量辨识。

## 实车手柄控制

本分支使用 **200 Hz LQI 平衡控制器**：六状态反馈加位置、航向误差积分，直接生成左右轮电流指令。电流环带宽保持 400 Hz，DOB 保留。当前增益、速度参考超前补偿及手柄位置参考经过 MATLAB 与实机筛选，数据、测试范围和复现步骤见 [LQI 实测精调](experiments/lqi-tune-20261206/README.md)；初版设计见 [LQI 控制器验证](experiments/lqi-20261206/README.md)。

固件自动连接已配置的 Xbox BLE 手柄（`FC:0B:58:01:99:76`）。上电完成电机对齐后，摇杆回中再按 **RB**，从支撑板起立并进入平衡；按 **LB** 停止电机输出。两键同时按以 LB 为准，长按 RB 不重复启动，运行中再按 RB 不重置控制器。

左摇杆上下控制前进/后退，右摇杆左右控制转向；松杆制动并保持停车位置与航向。断连或超过 300 ms 未收到输入时按松杆处理，保持平衡。LB 是直接停机，不执行自动回中。

串口 `PAD` 可查看连接、报文年龄、摇杆和按键；验证记录见 [手柄接入验证](experiments/gamepad-20261206/README.md)。

DOB 按轮速连续调节 35–55 Hz 极点，保留名义加速度增益 440、补偿比例 0.25 和每轮 ±0.35 A 限幅；台架辨识、MATLAB 回放、落地静止及动态复测与参数取舍见 [DOB 优化记录](experiments/dob-20261206/README.md)。

## 获取模型

本仓库使用Git LFS保存FreeCAD工程和仿真网格。先安装Git LFS，再克隆：

```bash
git lfs install
git clone https://github.com/BGzEroll/foc_balance_car.git
cd foc_balance_car
git lfs pull
```

GitHub网页上的“Download ZIP”是否包含LFS实体文件取决于仓库设置；需要原生工程与仿真网格时，建议用上述方式克隆。

完整高精度STEP/STL/OBJ导出包放在 [Releases](https://github.com/BGzEroll/foc_balance_car/releases/tag/v1.0.0)，下载后在仓库根目录解压，会恢复到 `模型/导出的模型/`。这些CAD导出采用毫米单位；仿真模型采用米、千克、秒。

## 文件入口

MATLAB三维动力学仿真：初次使用打开 [`matlab/3D仿真/launch_balance_panel.m`](matlab/3D仿真/launch_balance_panel.m)，点击MATLAB的“运行”，用中文面板选择动作，再更新原生3D动画。控制器支持六状态LQR与级联PID；模型使用三刚体、六自由度基座和轮地接触，包含行驶、转向、外力与起伏地形；详细说明及命令入口见 [`matlab/README.md`](matlab/README.md)。

| 入口 | 用途 |
|---|---|
| [模型说明](模型/README_从这里开始.md) | 工程树、坐标、质量口径、建模假设和各软件使用说明 |
| [模型档案](模型/平衡车模型档案.xlsx) | 四视图、尺寸、称重及俯仰/偏航参数 |
| `模型/freeCAD工程/平衡车_最终.FCStd` | 继续建模；车身与两侧旋转组分层 |
| `模型/仿真模型/` | URDF、ROS2描述包、SDF、MuJoCo和MATLAB入口 |
| `模型/参数与图片/` | 机械参数与验证记录 |
| `模型/源数据与依据/整理前_R6.FCStd` | 整理前完整元件模型 |

已完成FreeCAD装配关系核对、STEP回读、MATLAB URDF导入、MuJoCo短时步进和Simscape Multibody三维平衡恢复验证。ROS2/Gazebo尚未实际启动；接触、驱动和传感器参数仍需按实物标定。

## 文件管理

- 普通Git：代码、说明、参数、图片和Excel。
- Git LFS：原生FreeCAD工程及仿真网格；修改后正常 `git add` / `git commit` / `git push`。
- Releases：完整高精度CAD导出，避免将大型生成文件反复写入Git历史。
- 本地保留：FreeCAD自动备份、缓存和过程记录，由 `.gitignore` 排除。

上游模型来自 [立创开源广场原项目](https://oshwhub.com/yeharold/foc-balance-caresp32s3arduino)，装配、尺寸与质量根据实物补充。详细来源见模型说明。


LQR参数计算：打开 [`matlab/LQR参数计算/calculate_lqr.m`](matlab/LQR参数计算/calculate_lqr.m)，修改顶部的质量、惯量、Q/R和采样周期，点击“运行”即可在命令窗口输出K矩阵。

FOC电机仿真：打开 [`matlab/FOC电机仿真/launch_foc_demo.m`](matlab/FOC电机仿真/launch_foc_demo.m)，查看ZD2808的电流阶跃、转矩反向、带载和母线电压饱和。参数及估计范围见该目录的README。

