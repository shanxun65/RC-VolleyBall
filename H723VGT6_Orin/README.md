# H723VGT6 Orin Controller

基于 STM32H723VGT6 的底盘控制工程，包含 SBUS 遥控器输入、NVIDIA Orin FDCAN 通信、全向轮底盘控制及击打机构时序。

## 开发环境

- MCU：STM32H723VGT6
- IDE：Keil MDK 5
- 编译器：ARM Compiler 5.06 update 6 (build 750)
- CubeMX 配置：`H723VGT6_Demo/H723VGT6_Demo.ioc`
- Keil 工程：`H723VGT6_Demo/MDK-ARM/H723VGT6_Demo.uvprojx`

## 目录结构

- `H723VGT6_Demo/Core`：CubeMX 生成的启动和外设初始化代码
- `H723VGT6_Demo/Drivers`、`Middlewares`：ST、CMSIS 等第三方组件
- `H723VGT6_Demo/User_alg`：算法模块
- `H723VGT6_Demo/User_drv`：硬件驱动封装
- `H723VGT6_Demo/User_dvc`：设备与通信协议模块
- `H723VGT6_Demo/User_chariot`、`User_ita`、`User_tsk`：底盘、机器人控制与任务调度

## 构建

1. 使用 Keil MDK 打开 `H723VGT6_Demo/MDK-ARM/H723VGT6_Demo.uvprojx`。
2. 选择 `H723VGT6_Demo` target。
3. 执行 Rebuild，生成 AXF 和 HEX 文件。

编译产物、本机 IDE 配置、调试工具和重复工程压缩包不会提交到仓库。硬件通信协议 PDF 保留在仓库中供联调参考。

## 预留功能

- `Enum_Sprint_Status` 以及底盘的旋转、升降控制状态保留给后续控制策略；当前未实现的底盘模式会按失能处理，防止沿用旧电机目标值。
- 俯仰电机控制、SBUS VRA 俯仰映射和 UART7 调试输出仍保留在源码中，但尚未接入当前执行路径。
- Orin 大端序解析和扩展 CAN 字段属于协议预留，启用前需要与上位机协议共同确认。

## 版权说明

自有模块的文件头标明对应作者和版权。ST、ARM、CMSIS、Unitree 等第三方源码及许可证保持原样。本仓库暂未声明统一的开源许可证。
