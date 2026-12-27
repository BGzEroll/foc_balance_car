# 由机械参数复算电流反馈增益

在仓库根目录执行 `python -m pip install numpy scipy` 和 `python control/lqi/design.py`。输出对应 [balance.cpp](../../firmware/main/balance.cpp) 的 `gains::common` 和 `gains::differential`。固件直接使用常量，构建不需要 Python 科学计算包。

[plant.json](plant.json) 给出 SI 制参数。body_mass、wheel_mass 分别为车身和单侧旋转组质量。wheel_radius、track 是轮半径和接触中面间距。com_height、com_forward 相对轮轴中点。pitch_inertia 取过车身重心的俯仰惯量，wheel_inertia 取单轮自转惯量，yaw_inertia 已含两轮自转的偏航折算项。见[机械参数依据](../../mechanical/reference/机械参数计算依据.md)。gravity 取 9.80665 m/s²。Kt 为 700 KV 的标称换算值 1.5 × 60 / (2π√3 × 700) N·m/A。

纵向方程以轮轴位移和俯仰角为广义坐标。令 h 为轮轴至车身重心距离，r 为轮半径，m 为车身质量。惯性矩阵的对角项为含车轮自转折算的整车质量和车身绕轮轴惯量，交叉项为 mh。重力项为 [0, mghθ]，电机项为 Kt × [1/r, −1] × (左电流 + 右电流)。偏航角加速度等于 Kt × 轮距 × (右电流 − 左电流) / (2r × 等效偏航惯量)。

| 通道 | 状态顺序 | Q 对角线 | R |
|---|---|---|---|
| 纵向 | 位置、速度、俯仰角、俯仰角速度、位置误差积分 | 100, 4, 50, 0.25, 25 | 0.5 |
| 偏航 | 航向角、航向角速度、航向误差积分 | 80, 2, 1 | 0.5 |

以 5 ms 零阶保持离散化后增广积分状态。物理状态使用实测减参考，前进、前倾、左转为正。电流输出为 −Kx，随后按积分值加 dt × (参考 − 实测) 更新，航向差取最短角。实际固件额外处理限幅、抗饱和和参考变化，详见[整车控制](../../docs/balance-control.md)。
