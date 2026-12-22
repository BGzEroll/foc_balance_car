# 纯 Iq Actor 实验

基准为 main 的 9a45bf766a9fcf7d1fd52717cf701b61615f764a。本目录保存 MuJoCo 训练与实车控制核心的仿真对照、串口 RAM HIL 固件和实验脚本。训练在 WSL CUDA 上执行，评估可使用 CPU。生成的轨迹、权重、固件镜像和报告不进入普通 Git 历史。

- code/car_env.py 以仓库原有三刚体 MJCF 为基础，使用真实接触地形，统一电流限幅、执行器模型和观测时序。
- code/baseline.cpp 调用原项目的测量状态 LQI 与手柄参考函数，附可选的原编码器 DOB 方程。主机仿真的 DOB 采样周期与固件实际编码器任务有所不同。
- Actor 的推理仅做浮点矩阵、ReLU 或循环网络、tanh 与电流映射。转矩常数来自标称 KV，机械参数来自项目 CAD。训练侧允许参考 Teacher，运行侧没有 Teacher。
- hil 是完全在 RAM 上运行的独立 UART 程序，只启用 UART，协议没有实际电机输出入口。
