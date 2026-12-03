# infantry_H723 — RoboMaster 步兵主控固件

基于 **STM32H723** 的 RoboMaster 步兵机器人固件, 采用 **云台板 + 底盘板双板架构**: 两板共用本工程, 由编译期开关区分角色,
设计上经一路 CAN 互连 (板间链路当前在编译期关闭)。

- 芯片: STM32H723VGT6（以 `infantry_H723.ioc` 为准，Cortex-M7，硬件浮点）
- 框架: STM32CubeMX 生成底层 + CMake/Ninja 构建 + FreeRTOS (CMSIS-OS2)
- 语言: C/C++ 混合, 全中文 Doxygen 注释
- 生成工程: `infantry_H723.ioc` (修改外设配置后用 CubeMX 重新生成 `Core/`, 不要手改生成文件, 用户代码一律写在
  `USER CODE` 区或 Application/Modules/BSP 三层)

## 分层架构

```
┌─────────────────────────────────────────────────────┐
│ Application/  整车业务: Robot.cpp 装配 + 云台/底盘/发射 │  ← 本层决定"做什么"
├─────────────────────────────────────────────────────┤
│ Modules/      能力层: 电机驱动、PID、遥控、急停、双板通信 │  ← 本层提供"怎么做"
│               IMU、消息中心、蜂鸣器/LED 任务            │
├─────────────────────────────────────────────────────┤
│ BSP/          板级支持: FDCAN/UART/PWM/RTT 封装        │  ← 本层封装"用什么"
├─────────────────────────────────────────────────────┤
│ Core/ Drivers/ Middlewares/  CubeMX 生成 + HAL + RTOS │  ← 生成代码, 不手改
└─────────────────────────────────────────────────────┘
```

分层文档: [Application/README.md](Application/README.md) · [Modules/README.md](Modules/README.md) · [BSP/README.md](BSP/README.md)
双板装配与板间协议: [docs/dual-board-isolation.md](docs/dual-board-isolation.md)

## 当前状态 (2026-12)

| 子系统 | 状态 | 说明 |
|---|---|---|
| 云台 (达妙电机, FDCAN1 / FDCAN3) | 🔶 台架调试中 | yaw DM4310 接 FDCAN1; aim pitch DM4310 和折叠 pitch DM4340 接 FDCAN3。三轴均为 LQI 位置控制 (手填增益), 转矩限幅 3 N·m; yaw 当前用电机编码器闭环 |
| 底盘 (M3508×4 + 拨弹 M2006, FDCAN1) | 🔶 已实现, 未联调 | 四轮控制和拨弹控制已实现; 板间链路关闭时收不到命令, 轮子保持停止 |
| 板间链路 | ⏸ 已关闭 | `ENABLE_INTERBOARD=false`。云台板链路在 FDCAN1 (经典模式), 底盘板在 FDCAN2 (FD 模式), 两端帧格式需统一后才能通信 |
| UART7 | ✅ 已启用 | 云台板输出 aim pitch 轴 10 列; 底盘板输出四轮 12 列; 10ms 周期 |
| 遥控 | ✅ 已启用 | FS-i6X SBUS (UART5); 掉线判定 100ms |
| 安全 | 🔶 仅云台板 | 云台板产生安全状态; 遥控在线且 `SWD` 不在 DOWN 即允许输出, 没有上电解锁手势 |
| 发射 | 🔶 已实现 | 摩擦轮在云台板 (FDCAN2), 拨弹在底盘板; 拨弹触发经板间链路转发, 链路关闭时拨弹不会动作 |
| DJI 驱动 | ✅ 已实现 | M3508 / M2006 |
| 达妙驱动 | ✅ 已实现 | MIT 模式, dm4310 / dm4340 |
| PID / LQI | ✅ 已实现 | 条件积分抗饱和; LQI 手填增益, 可选上电求解 |
| 姿态传感器 | 🔶 部分启用 | 云台板使用 USART1 上的 EXAMEN; 板载 BMI088 任务已实现但关闭; 加热未接入 |
| CMSIS-DSP / Kalman | ✅ 编译接入 | C++20; Kalman 头文件已加入工程, 尚未用于控制 |

当前两块板的装配 (详见 [docs/dual-board-isolation.md](docs/dual-board-isolation.md)):

- **云台板**: FDCAN1 控制 yaw, FDCAN3 控制 aim pitch 和折叠 pitch, FDCAN2 接双摩擦轮, UART5 接遥控接收机, USART1 接
  EXAMEN 姿态传感器, UART7 输出 aim pitch 轴遥测。
- **底盘板**: FDCAN1 控制四轮 M3508 和拨弹 M2006, UART7 输出四轮遥测。
- 板间链路、板载 IMU 和 USB 虚拟串口目前在编译期关闭。

已知风险: 板间链路关闭, 底盘板收不到任何命令; 云台板 FDCAN1 与底盘板 FDCAN2 的帧格式不一致, 打开链路前需要先统一;
没有上电解锁手势, 上电前应把遥控 `SWD` 放在 DOWN。操作说明见 [Application/shoot/README.md](Application/shoot/README.md)。

## 构建与烧录

### 依赖

- `arm-none-eabi-gcc` (工具链前缀, 需在 PATH 中; 工具链文件 `cmake/gcc-arm-none-eabi.cmake`)
- CMake ≥ 3.22, Ninja
- (烧录调试) OpenOCD + CMSIS-DAP 调试器, 配置见 `stm32h7_daplink.cfg` (SWD, 1MHz 时钟)

### 命令

```bash
# 配置 + 构建 (CMakePresets.json 提供云台板/底盘板各 Debug/Release 两个预设)
cmake --preset Debug-Gimbal
cmake --build build/Debug-Gimbal

# 底盘板
cmake --preset Debug-Chassis
cmake --build build/Debug-Chassis

# 产物: build/Debug-Gimbal/infantry_H723.elf
#       build/Debug-Chassis/infantry_H723.elf
```

### 烧录与调试

```bash
# OpenOCD 烧录 (DAPLink/CMSIS-DAP)
# 云台板
openocd -f stm32h7_daplink.cfg -c "program build/Debug-Gimbal/infantry_H723.elf verify reset exit"

# 底盘板：把路径替换为 build/Debug-Chassis/infantry_H723.elf
```

- 调试日志走 SEGGER RTT (`BSP/log/`), 在 J-Link RTT Viewer 或支持 RTT 的上位机中读取, 不占用串口。
- 首次上电前核对 `Application/RobotConfig.hpp` 中的板卡角色 (`INFANTRY_BOARD_GIMBAL`) 和各模块开关, 以及
  `Core/Inc/board_can_config.h` 中每路 CAN 的模式; 云台参数见 `Application/gimbal/GimbalConfig.hpp` 的注释。

### 宿主机单元测试

纯逻辑模块（姿态解算、LQI 控制器、目标限幅、底盘跟随、遥控映射、SBUS 与 EXAMEN 协议解析、遥测格式）以及消息中心的 C 实现可在宿主机测试，必须使用主机 g++：

```bash
cmake -S tests -B build/host-tests -G Ninja -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Debug
cmake --build build/host-tests --parallel
ctest --test-dir build/host-tests --output-on-failure
```

## 关键机制速查

| 机制            | 位置                                   | 一句话                                                                   |
|-----------------|----------------------------------------|--------------------------------------------------------------------------|
| 输出总开关      | `Modules/safety/`                      | 云台板执行器的总开关: 遥控在线且 `SWD` 不在 DOWN 时允许输出; 底盘板以板间转发的安全状态为准 |
| 电机连续角度    | `Modules/motor/dji/dji.cpp`            | 仅首帧建立角度基准, 没有反馈超时重锚, 反馈中断后的累计角度不保证准确     |
| 位置目标管理    | `Modules/motor/target.h`               | 位置目标首帧同步当前位置, 并按标定行程限幅                                |
| CAN 注册        | `BSP/README.md` can 一节               | 经典与 FD 控制器各只接受一种后端; 电机只能挂在经典模式的控制器上          |
| 双板话题        | `Modules/communication/interboard.cpp` | 话题 ID + 序号/分片, 最新值邮箱语义, 无重发; 帧格式跟随链路所在控制器的模式 |
| DMA 内存约束    | `BSP/README.md` 内存布局节             | DMA 缓冲必须放 `.axi_bss` (DTCM 对 DMA 不可见)                           |
| UART 不定长接收 | `BSP/usart/usart.hpp`                  | DMA+Idle, 半传输中断已关 (HAL 设计缺陷规避)                              |
| FreeRTOS 堆     | `Core/Inc/FreeRTOSConfig.h`            | 32 KB (与 `.ioc` 一致); 任务栈和队列都从堆分配, 新增任务前核对余量; 用 CubeMX 重新生成后需再次确认该值 |

## TODO / 已知问题

- [ ] 统一板间链路两端的帧格式并打开 `ENABLE_INTERBOARD`, 上板验证底盘 `NoFollow` 模式
- [ ] 恢复底盘跟随: 启用 EXAMEN yaw 闭环和底盘板 IMU, 并完成 [docs/imu-yaw-follow.md](docs/imu-yaw-follow.md) 中的标定
- [x] 底盘模块软件实现 (M3508 × 4、板间指令、掉线保护、拨弹闭环)
- [ ] 底盘轮速上限、方向和 PI 实车标定
- [ ] 折叠 pitch 预设位置和限位的实车核对
- [ ] 发射机构实车方向与射速标定; 裁判热量门控
- [ ] 拨弹连发和执行状态回传 (当前只有单发触发)
- [ ] 上电解锁手势 (当前遥控在线即允许输出)
- [ ] IMU 加热闭环接入整车初始化
- [ ] LED 状态指示; 蜂鸣器接入解锁/报警逻辑 (蜂鸣器任务的静音延时目前没有执行)
- [ ] 裁判系统接入 (UART), 支撑功率限制与热量管理
