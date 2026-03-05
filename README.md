# lower_level

本项目是一个基于 **STM32G474** 微控制器的机械臂下位机控制端固件，主要运行 **FreeRTOS**。它负责完成各类电机的底层驱动与控制、与上位机的通信指令解析、设备状态的上报以及真空吸盘和夹爪等执行器的控制   
需结合上位机使用，上位机代码仓库：https://github.com/JZT-XJTU/arm_6dof

## 硬件平台与外设
- **MCU**: STM32G474 系列
- **通信接口**: FDCAN (与上位机和各电机通信) / UART （调试串口）
- **支持的电机设备**: 
  - DJI 电机
  - AK80 系列电机
  - DM 系列电机
  - 灵足EL05 电机

## 软件功能架构
项目分为几个核心层次：

### 任务层 (`Tasks/`)
- **`Task_Motor_Ctrl`**: 核心电机控制任务，结合 PID 算法实现电机的闭环控制。
- **`Task_State_Report`**: 状态上报任务，定期向上位机反馈系统的各项状态数据（如电机位置、速度、电流等）。
- **`Task_Upper_Parser`**: 上位机协议解析任务，接收并解析上位机下发的动作指令。
- **`Task_Vacuum_gripper`**: 真空吸盘和夹爪的专用控制任务。

### 驱动层 (`Driver_Motor/`)
- 封装了不同型号电机的具体通信与编码器解析逻辑 ( `Driver_AK80.c`, `Driver_dji.c` 等)。
- **PID 控制器** (`pid.c`)：提供统一的闭环控制计算。

### 板级支持包 (`BSP/`)
- **`bsp_can`**: 针对 FDCAN 的收发接口与过滤器配置。
- **`bsp_dwt`**: 基于 DWT (Data Watchpoint and Trace) 寄存器的纳秒/微秒级精确延时。

## 构建与开发环境

本项目已配置好 **CMake** 构建系统，并且可通过 VS Code + STM32 扩展进行开发与调试。

### 依赖工具
1. [CMake](https://cmake.org/) (>= 3.22)
2. [GNU Arm Embedded Toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) (`arm-none-eabi-gcc`)
3. [OpenOCD](https://openocd.org/) (用于下载与调试)
4. VS Code 及相关 C/C++、CMake 扩展

### 编译项目
使用命令行编译：
```bash
# 生成系统构建文件（推荐使用 Ninja 或 Make）
cmake -B build/Debug -DCMAKE_BUILD_TYPE=Debug

# 编译执行
cmake --build build/Debug
```
*或者直接在 VS Code 中运行 `CMake: Build` 任务。*

### 烧录与调试
项目中自带了 `openocd.cfg` 配置文件。可以直接使用 OpenOCD 将编译好的 `.elf` 固件刷入芯片：
```bash
openocd -f openocd.cfg -c "program build/Debug/lower_level.elf verify reset; shutdown"
```

## 目录结构简要说明
```text
lower_level/
├── BSP/                  # 底层硬件接口增强 (CAN, DWT)
├── Core/                 # CubeMX 生成的用户核心代码 (main.c, gpio, fdcan, usart)
├── Debug/                # 调试相关工具代码
├── Driver_Motor/         # 电机驱动及 PID 控制算法
├── Drivers/              # STM32 HAL库及 CMSIS 头文件
├── Middlewares/          # FreeRTOS 等第三方中间件
├── Tasks/                # FreeRTOS 用户任务代码
├── cmake/                # CMake 交叉编译工具链配置
├── CMakeLists.txt        # CMake 工程配置头文件
└── openocd.cfg           # OpenOCD 烧录/调试配置文件
```
