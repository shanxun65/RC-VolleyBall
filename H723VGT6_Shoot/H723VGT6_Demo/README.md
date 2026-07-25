# H723VGT6 Shoot

基于 STM32H723VGT6 的机器人运动与发射机构控制工程。项目包含 SBUS 遥控输入、四全向轮底盘、DJI 电机、GO-M8010-6 执行器、串口调参与设备通信模块。

## 开发环境

- MCU：STM32H723VGT6（Cortex-M7）
- 配置工具：STM32CubeMX
- 工程：Keil MDK-ARM 5.32
- 编译器：ARMCC 5.06 update 6（build 750）

## 构建

1. 安装对应 STM32H7 Device Family Pack 和 ARMCC 5 编译器。
2. 使用 Keil 打开 `MDK-ARM/H723VGT6_Demo.uvprojx`。
3. 选择 `H723VGT6_Demo` target 并执行 Rebuild。

生成文件位于 `MDK-ARM/H723VGT6_Demo/`，该目录不会提交到 Git。

## 目录

- `Core/`：STM32CubeMX 生成的启动和外设初始化代码。
- `Drivers/`、`Middlewares/`：ST、CMSIS 等第三方组件。
- `User_drv/`：板级 CAN、UART、定时器和执行器通信驱动。
- `User_dvc/`：遥控器、电机及其他设备抽象。
- `User_alg/`：PID、滤波、斜坡和状态机算法。
- `User_chariot/`：底盘运动学与轮组控制。
- `User_ita/`：遥控输入到机器人动作的交互逻辑。
- `User_tsk/`：初始化、周期任务和外设回调入口。

## 预留功能

以下接口为后续扩展保留，默认不启用：

- TIM4 周期任务；
- FDCAN2、FDCAN3 设备回调；
- UART1 OPS9、UART8、UART9 和 UART10 Orin 回调；
- 发球过程中的底盘转向状态机。

启用预留功能时，应同步检查中断周期、总线带宽和失联保护逻辑。

## 上板检查

- 确认 SBUS 通道、拨杆方向和 failsafe 行为符合当前遥控器配置。
- 确认四个底盘电机的方向、编号和运动学符号。
- 确认 USART2/USART3 的执行器反馈能够与轮询发送对象正确对应。
- 测量 1 ms 定时任务的最坏执行时间，避免串口和 CAN 中断拥塞。

## 第三方代码

仓库包含 STMicroelectronics、ARM CMSIS、Unitree Robotics、USTC-RoboWalker 和 RoboPioneer 来源的代码。相关文件保留其原始版权及许可声明；新增修改署名不替代原始权利归属。
