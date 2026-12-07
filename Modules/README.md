# Modules 层文档

Modules 层是"能力"层: 提供与应用无关的驱动、算法和服务, 不含整车业务逻辑。每个模块只依赖 BSP 和更底层的 Modules, 应用层
(`Application/`) 通过各模块的命名空间接口使用它们。本文按 2026-12-03 的代码核对; 各模块是否参与装配由
`Application/RobotConfig.hpp` 的编译期开关决定。

## 任务与中断总览

### FreeRTOS 任务

栈单位为字节。"当前"一列按 2026-12-03 的开关取值。

| 任务名            | 优先级      | 周期/阻塞点        | 栈  | 创建位置                                          | 当前                         |
|-------------------|-------------|--------------------|-----|---------------------------------------------------|------------------------------|
| GimbalTask        | High        | 1ms                | 2048 | `Application/gimbal/gimbal.cpp`                   | 云台板启用 (属应用层)        |
| ShootTask         | High        | 1ms                | 3072 | `Application/shoot/shoot.cpp`                     | 云台板启用                   |
| ChassisTask       | High        | 1ms                | 2048 | `Application/chassis/chassis.cpp`                 | 底盘板启用                   |
| SafetyTask        | AboveNormal | 1ms                | 1024 | `Modules/safety/safety.cpp`                       | 云台板启用                   |
| ImuTask           | AboveNormal | 2ms (500Hz)        | 3072 | `Modules/imu/ImuTask.cpp`                         | 关闭 (`ENABLE_IMU`)          |
| InterboardTask    | AboveNormal | 2ms 轮询           | 2048 | `Modules/communication/interboard.cpp`            | 关闭 (`ENABLE_INTERBOARD`)   |
| ExamenPitch       | Normal      | 500ms 轮询         | 1536 | `Modules/imu/ExamenPitch.cpp`                     | 云台板启用                   |
| EncoderSerialTask | Normal      | 10ms               | 2048 | `Modules/communication/encoder_serial_task.cpp`   | 启用 (`ENABLE_ENCODER_UART7`) |
| UsbSerialTask     | Normal      | 10ms               | 2048 | `Modules/communication/usb_serial_task.cpp`       | 关闭 (`ENABLE_USB_SERIAL`)   |
| BuzzerTask        | Normal      | 1s                 | 1024 | `Modules/BUZZER/buzzer_task.cpp`                  | 关闭 (`ENABLE_BUZZER`)       |
| Bmi088Heater      | BelowNormal | ~1.3s (温度刷新率) | 2048 | `Modules/imu/Bmi088Heater.cpp`                    | 未接入                       |

### 中断上下文 (ISR 内只做解析/复制/入队, 禁止阻塞)

| 中断源            | 处理函数                                  | 下游                                                                                   |
|-------------------|-------------------------------------------|----------------------------------------------------------------------------------------|
| FDCAN1/2/3 RX FIFO | `BSP/can/can.cpp` `DrainFifo`            | 按控制器模式和过滤器索引找到实例, 更新 `Output` 后回调: DJI/DM 电机反馈解析、板间帧入队 |
| UART5 DMA+Idle    | `Modules/rc/rc.cpp` `OnReceive`          | 解析 SBUS 帧并发布遥控快照                                                             |
| USART1 DMA+Idle   | `Modules/imu/ExamenPitch.cpp` `Receive`  | 解析 EXAMEN 姿态帧并更新最新样本                                                       |
| SPI2 DMA 完成/错误 | `BSP/imu/Bmi088.cpp` HAL 回调            | 释放信号量唤醒 ImuTask (仅 `ENABLE_IMU`)                                               |
| USB CDC OUT       | `usbd_cdc_if.c` `CDC_Receive_HS`         | 重新准备接收缓冲区, 不回传收到的数据                                                   |

UART7 当前只用于 DMA 发送遥测, 没有接收。

---

## algorithm/ — 控制算法

### pid — 通用 PID

`pid.h` / `pid.cpp`。与 HAL、设备完全无关。

- **算法**: P + I + D (微分作用于测量值, 目标阶跃不产生微分冲击)。
- **抗饱和**: 积分独立限幅 (`integral_min/max`) + 条件积分 — 输出饱和且误差与饱和同向时暂停积分, 反向后自动恢复。
- **参数校验**: `Configure()` 拒绝 NaN、输出区间不含 0 等非法配置; "全零参数"在电机场景表示该环停用。
- **失败安全**: `Update()` 遇到未配置、NaN 或 `dt <= 0` 时返回 0 并清空状态。
- 约定: `dt_s` 单位秒; 电机角度环单位为度和度每秒, 电流环为指令码, 加热环为摄氏度和占空比。

### LQI

`Modules/algorithm/LQI/`。`LQIController` 是云台三轴使用的状态反馈控制器: 由角度误差、速度和误差积分三项计算转矩,
带积分限幅和条件积分抗饱和。`LQI_Solve()` 可在上电时按离散模型和 Q/R 求解增益; 当前三轴均使用手填增益。配置见
`Application/gimbal/GimbalConfig.hpp`。

### LADRC / KalmanFilter

`Modules/algorithm/LADRC/` 为二阶 LADRC (三阶线性扩张状态观测器); `Modules/algorithm/KalmanFilter/` 为基于 CMSIS-DSP
矩阵运算的通用卡尔曼滤波头文件。两者尚未接入任何控制回路。

## motor/ — 电机驱动

两类电机驱动都通过 `CAN_<classicCan>::Register()` 注册, 因此电机所在控制器必须配置为经典 CAN 模式; 注册只允许在
调度器启动前进行。

### dji — DJI 电调驱动

支持 M3508 (C620, 指令范围 ±16384) 和 M2006 (C610, ±10000)。GM6020 已不再支持: `GM6020` 枚举仍在, 但初始化会被拒绝。

- **反馈**: 反馈 ID `0x201..0x208`。CAN 回调校验 8 字节反馈帧, 解析机械角、转速和电流; M3508 带温度, M2006/C610 没有
  温度反馈。
- **连续角度** `total_angle`: 首帧用单圈角初始化并递增 `angle_epoch`; 之后用 `MotorEncoderDelta` 累加相邻两帧的最短增量。
  没有反馈超时重锚, 反馈中断期间转过半圈以上会使恢复后的累计角度不准确。
- **控制**: 按物理总线和指令帧 ID 分组打包, `0x200` 对应 ID1-4, `0x1FF` 对应 ID5-8, 每帧 4 个大端 `int16` 槽位。未使能的
  电机按零输出打包。
- **反向**: `reverse` 同时作用于反馈 (角度、速度、电流) 和输出。
- **实例管理**: 16 个静态实例槽。

上层职责: 每周期写入 `motor_settings` 中的目标值并用 Enable/Disable 控制输出; 反馈 ID 必须唯一。

### dm — 达妙 MIT 驱动

只保留 MIT 模式, 支持 `dm4310` 和 `dm4340`。接口、发送频率和停止/失能的区别见 [dmmotor.md](motor/dm/dmmotor.md)。

### motor_common.h / target.h

`motor_common.h` 定义闭环组合、方向标志、上层写入的控制设定和反馈结构。`target.h` 是与 HAL 无关的目标管理工具:
`MotorEncoderDelta` (13 位编码器跨零最短增量)、`MotorSpeedTarget` (带加速度限制的速度目标)、`MotorAngleLimits` /
`MotorAngleTarget` (位置目标管理: 首帧同步当前位置、按摇杆速率推进、按标定行程限幅)。

## rc — 遥控器 (FS-i6X / SBUS)

- **链路**: UART5 (PC12 TX / PD2 RX), 100000 波特率、8 位数据、偶校验、2 位停止位, DMA+Idle 接收, 只收不发。
- **协议**: `FSi6x.hpp` 解析 25 字节 SBUS 帧 (帧头 `0x0F`、帧尾 `0x00`、16 个 11 位通道)。带掉帧或失控标志的帧, 以及
  任一已映射通道超出 172..1811 的帧都会被丢弃。
- **通道映射** (`FSi6xConfig.hpp`): 通道 1-6 依次对应右摇杆水平、右摇杆垂直、左摇杆垂直、左摇杆水平、左旋钮、右旋钮;
  发射机通道 7-10 对应拨杆 `SWA`-`SWD`。开关原始值低于 598 判为 UP, 高于 1417 判为 DOWN, 其余为 MIDDLE。
- **接口**: 没有独立任务, 解析在串口中断内完成并在临界区发布快照。任务侧用 `rc::Snapshot()` 读取完整快照,
  `RightHorizontal()` 等函数返回归一化并去死区后的摇杆值。`rc::IsOnline()` 要求最近 100ms 内收到过合法帧。

## safety — 急停与输出许可

只在云台板运行 (`ENABLE_SAFETY`), 每 1ms 判定一次。

- **急停**: `SWD` 拨杆处于 DOWN 时立即撤销输出许可; 遥控离线同样撤销。
- **许可**: 遥控在线且 `SWD` 不在 DOWN 时, 下一个判定周期就允许输出。头文件和注释里提到的"摇杆居中、连续三次判定后
  解锁"没有实现 (`DEBOUNCE_COUNT` 未被使用), 因此上电前应先把 `SWD` 放在 DOWN 位置。
- **接口**: `ShouldOutput()` 是云台板执行器输出的总开关 (首次判定前返回 false); `IsEStopped()`、`SWDDown()` 供状态展示。
  底盘板不运行本模块, 以板间转发的安全状态为准。

## communication/ — 通信

### interboard — 双板 CAN 链路

板间话题的名称、布局和超时见 [docs/dual-board-isolation.md](../docs/dual-board-isolation.md)。

- **控制器**: 由 `Core/Inc/board_can_config.h` 的 `INFANTRY_INTERBOARD_FDCAN` 选择 (云台板 FDCAN1, 底盘板 FDCAN2), 与同一路
  上的电机共用 `CAN_<T>::Register()` 注册, 不独占控制器。
- **帧格式**: 跟随该控制器的模式。经典模式下每个话题分片发送 (2 字节头: 话题 ID、序号高 4 位 + 分片号低 4 位; 每片最多
  6 字节); FD 模式下单帧发送 (4 字节头: 话题 ID、序号、业务长度、版本 `0xA1`; 业务数据最多 60 字节)。两块板必须使用
  相同的帧格式和协议版本。
- **标识**: 云台板发送 `0x301`、接收 `0x302`, 底盘板相反; 话题 0 用作心跳。
- **时序**: 任务每 2ms 轮询, 每轮最多发送 2 帧 (含心跳)。心跳周期 100ms, 300ms 没有有效帧判定离线, 经典分片重组限时
  50ms。发送时始终为同路电机保留 4 个 TX FIFO 槽位。
- **可靠性**: 没有应用层确认和重发, 依赖消息中心的"最新值"语义。接收侧按本板中断到达时刻记录时间, 应用须自行检查
  超时; 链路在线不代表某条指令仍然有效。
- **链路状态**: 经 `interboard/link` 主题 (`LinkStatus`) 发布在线标志、收发帧数、丢帧数和发送失败数。
- **话题注册**: `RegisterTxTopic()` / `RegisterRxTopic()` 必须在 `interboard::Start()` 之后、调度器启动之前调用; 两端使用
  相同的 ID 和长度, 一端发送、另一端接收。
- 当前 `ENABLE_INTERBOARD=false`, 两块板都不启动该任务。

### message_center — 板内发布/订阅

C 实现, 最新值邮箱 (队列深度 1): `PubRegister` / `PubPushMessage` 发布, `SubRegister` / `SubGetMessage` 订阅。发布快于消费时
覆盖旧值, 使用方读到的是"最新值"而不是每一条消息。带时间戳的接口 `PubPushMessageAt` / `SubGetMessageWithTick` 可以随消息
传递发布或到达时刻。话题名最多 31 个字符; 话题在注册时分配内存, 只应在调度器启动前注册。板间话题建立在此基础上。

### usb_serial_task / uart_serial_task / encoder_serial_task — 调试串口

- **usb_serial_task**: USB CDC 连接后约每 10ms 发送一行 `Roll=...,Pitch=...,Yaw=...` (单位度), 数据来自板载 IMU; 最近
  100ms 没有有效姿态时每秒发送一次 `IMU not ready`。需要同时启用 `ENABLE_IMU` 和 `ENABLE_USB_SERIAL`, 当前两者都关闭。
- **uart_serial_task**: 早期的 UART7 回环任务, 没有调用方。
- **encoder_serial_task**: 当前使用的 UART7 遥测任务 (PE8 TX / PE7 RX, 921600 8N1), 只发送不接收, DMA 发送, 每 10ms 读取
  最新快照并输出一行 FireWater 格式的定点数。每个任务只接受一个快照提供者, 再次调用创建函数不会替换提供者。
  - 云台板输出 aim pitch 轴 10 列: 目标位置、实际位置、目标速度、实际速度、位置项转矩、速度项转矩、指令转矩、反馈转矩、
    编码器原始值、反馈有效标志。
  - 底盘板输出 FL/FR/BL/BR 四轮的目标转速、实际转速、反馈电流, 共 12 列。

## imu/ — 姿态传感器

### EXAMEN 外置姿态传感器 (云台板)

`ExamenProtocol.hpp` 定义纯逻辑的帧解析, `ExamenPitch.cpp` 负责串口接收和任务。

- **链路**: USART1 (PA9 TX / PA10 RX, 921600 8N1), DMA+Idle 接收。
- **帧格式**: 帧头 `0x36 0xAF`; 欧拉角帧类型 `0xA3`, 负载为 roll、pitch、yaw 三个小端 `int16` (单位 0.01°), 末尾为 CRC-8。
- **订阅**: 上电后依次发送停止、订阅 (200Hz)、启动三条命令; 超过 50ms 没有新样本视为无效, 任务每 500ms 检查一次,
  无数据时重新订阅。
- **接口**: `LatestEuler()` 返回欧拉角、由 ±180° 展开的连续航向角和差分得到的航向角速度; `LatestPitch()` 只取俯仰角。
  解析在串口中断中完成, 任务侧在临界区内读取最新样本。

### 板载 BMI088 (当前关闭)

`BSP/imu/Bmi088.cpp` 通过 SPI2 + DMA 读取加速度计和陀螺仪 (各自片选), 缓冲区放在 AXI SRAM。`ImuTask` 每 2ms 采样一次,
用四元数互补滤波器 `AttitudeEstimator` 输出横滚、俯仰、偏航和补偿后的航向角速度; 偏航以上电朝向为零, 没有磁力计时会
漂移。以上由 `ENABLE_IMU` 控制, 当前为 false。`ImuConfig.hpp` 的安装矩阵和陀螺零偏只在 ImuTask 中使用 (当前是单位矩阵
和零偏), 不参与云台 yaw 控制。`imu::Latest()` 在最近 100ms 没有新样本时返回 false。

### Bmi088Heater — 加热温控 (已实现, 未接入整车)

PID (输出 0~1 占空比) 控制 TIM3 CH4 PWM 驱动加热片; 目标温度必须低于截止温度, 读温失败或过温即停机。目前没有任何调用
点; 接入整车时需要在 `RobotConfig.hpp` 增加开关, 并在 `InfantryInit()` 中创建任务。

## BUZZER / LED — 人机交互

- **BUZZER**: BSP 层用 TIM12 CH2 (PB15) PWM 驱动 (`BuzzerOn/Off/SetDuty`), 任务层按 1s 鸣响、1s 静音的意图编写, 但静音
  延时没有执行, 启用后实际为持续鸣响。`ENABLE_BUZZER` 当前为 false。
- **LED**: 只保留说明文档 [LED/README.md](LED/README.md), 没有实现。

## 模块开发约定

1. **ISR 最小化**: 中断回调只做解析、标量写入或入队; 跨上下文数据用"最后写 tick + fence"或消息队列同步, 不自旋。
2. **失败安全**: 一切校验失败时输出收敛到零 (PID 返回 0、电机 Disable), 宁可不动不可乱动。
3. **内存**: 电机实例池为静态数组; 任务栈和队列在创建时从 FreeRTOS 堆分配, 消息中心话题在启动阶段的注册时分配。
   控制路径上不做动态分配。
4. **参数集中**: PID 初值、ID、限幅等放在各 `*Config.hpp` 或头文件常量中, 实车整定只改一处。
