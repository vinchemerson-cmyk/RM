# 双板隔离与板间控制架构（当前实现）

> 工程：RoboMaster 步兵 H723（`infantry`）
> 分支：`全向`　更新日期：2026-12-03
> 本文描述当前代码的实际装配与控制链路。构建验证见第 8 节；板间链路尚未重新上板联调。
> 惯性稳枪、跟随控制、标定和失效行为详见 [imu-yaw-follow.md](imu-yaw-follow.md)。

## 1. 一句话结论

板卡角色决定装配哪些模块。设计上由**云台板产生底盘速度指令与安全状态，经板间链路转发，底盘板只消费命令**，不依赖本地
遥控或本地安全任务。当前 `ENABLE_INTERBOARD=true`，两端的链路控制器都配置为带数据段提速的 CAN FD。这套配置尚未上板验证，
验证通过之前不能认为底盘能收到命令，需要确认的项目见第 9 节。

## 2. 角色矩阵

| 开关                    | 云台板（`INFANTRY_BOARD_GIMBAL=1`） | 底盘板（`=0`） | 说明                                 |
|-------------------------|-------------------------------------|----------------|--------------------------------------|
| `ENABLE_USB_SERIAL`     | false                               | false          | USB CDC 姿态打印                     |
| `ENABLE_IMU`            | false                               | false          | 板载 BMI088 采样与姿态解算           |
| `ENABLE_INTERBOARD`     | true                                | true           | 板间任务与板间主题注册               |
| `ENABLE_ENCODER_UART7`  | true                                | true           | 云台板输出 aim pitch 轴，底盘板输出四轮 |
| `ENABLE_BUZZER`         | false                               | false          | 两板共用开关                         |
| `ENABLE_RC`             | true                                | false          | FS-i6X SBUS 接收机只接云台板         |
| `ENABLE_SAFETY`         | true                                | false          | 安全状态由云台板产生并经板间转发     |
| `ENABLE_GIMBAL`         | true                                | false          | 三轴达妙电机；同时启动 EXAMEN 姿态任务 |
| `ENABLE_SHOOT`          | true                                | false          | 双摩擦轮                             |
| `ENABLE_CHASSIS`        | false                               | true           | 四轮和拨弹电机                       |

`RobotConfig.hpp` 由 `BoardRole` 派生后五个开关，并用 `static_assert` 锁定角色与开关的一致性。`Robot.cpp` 使用 `if constexpr`
装配：云台、发射和板间链路初始化失败时调用 `Error_Handler()`；底盘 `Init()` 失败只记录日志，底盘板继续启动。

## 3. CAN 资源

各板的控制器模式和位时序集中在 `Core/Inc/board_can_config.h`。

| 控制器 | 云台板                                                        | 底盘板                                   |
|--------|---------------------------------------------------------------|------------------------------------------|
| FDCAN1 | CAN FD（仲裁段 1 Mbit/s，数据段 5 Mbit/s），yaw DM4310 与板间链路共用 | 经典 CAN，四轮 M3508 和拨弹 M2006         |
| FDCAN2 | 经典 CAN，双摩擦轮                                             | CAN FD（仲裁段 1 Mbit/s，数据段 5 Mbit/s），板间链路 |
| FDCAN3 | 经典 CAN，aim pitch DM4310 和折叠 pitch DM4340                 | 经典 CAN，空闲                            |

- 仲裁段位速率均为 1 Mbit/s，均关闭自动重发。链路所在的两路控制器（云台板 FDCAN1、底盘板 FDCAN2）数据段为 5 Mbit/s，
  并在 `Core/Src/fdcan.c` 中开启了发送延迟补偿。DJI 电机驱动只支持经典 CAN，接 DJI 电机的控制器保持经典模式；达妙驱动按
  控制器模式选择后端。
- 板间标识：云台板发送 `0x301`、接收 `0x302`，底盘板相反；话题 0 用作心跳。
- 板间任务每 2ms 轮询一次，每轮最多发送 2 帧（含心跳），并且始终为同一路上的电机保留 4 个发送 FIFO 槽位。
- 帧格式跟随链路所在控制器的模式。当前两端都是 FD 模式，每个话题单帧发送（4 字节头加最多 60 字节业务数据，版本号
  `0xA1`）。驱动也保留了经典 CAN 的分片格式（2 字节头，每片最多 6 字节），控制器改为经典模式时自动启用。
- 云台板 FDCAN1 上 yaw 电机与板间链路共用总线。BSP 的 FD 后端只接受 FD 格式的帧，因此 yaw 电机必须以 FD 帧回复指令，
  否则驱动收不到反馈。

## 4. 板间主题

消息中心是**最新值邮箱**，不提供确认或重放；执行层必须自行检查超时。主题定义在 `Application/RobotCommand.hpp`。

### 4.1 底盘速度指令（话题 1，10 字节）

主题名 `chassis/command`，云台板发布，底盘板订阅。

| 字段             | 类型    | 单位和含义                                             |
|------------------|---------|--------------------------------------------------------|
| `com_vx_mmps`    | int16   | 前向速度，mm/s；跟随模式相对枪口，其余模式相对车体     |
| `com_vy_mmps`    | int16   | 左向速度，mm/s；坐标系同上                             |
| `com_yaw_ddps`   | int16   | 车体偏航角速度，0.1 °/s                                |
| `mode`           | uint8   | `chassis::Mode`                                        |
| `reserved`       | uint8   | 发送方置 0                                             |
| `sequence`       | uint16  | 发送侧递增，仅用于诊断丢帧                             |

`chassis::Mode`：`Disabled=0`、`NoFollow=1`、`FollowGimbal=2`、`Spin=3`、`Direct=4`。超时 100ms。

### 4.2 安全状态（话题 2，4 字节）

主题名 `chassis/safety`，云台板发布，底盘板订阅。超时 100ms。

| 字段       | 类型    | 含义                   |
|------------|---------|------------------------|
| `flags`    | uint16  | 见下表                 |
| `sequence` | uint16  | 发送侧递增             |

| 位   | 名称                   | 含义                                   |
|------|------------------------|----------------------------------------|
| bit0 | `kSafetyOutputEnabled` | 云台板 `safety::ShouldOutput()`        |
| bit1 | `kSafetyRcOnline`      | 云台板遥控在线                         |
| bit2 | `kSafetyEStopped`      | 云台板急停状态                         |
| bit3 | `kSafetySwitchDown`    | 遥控 `SWD` 拨杆处于 DOWN               |
| bit4 | `kSafetyRunRequested`  | 底盘运行请求                           |

### 4.3 云台跟随反馈（话题 3，12 字节）

主题名 `gimbal/yaw_follow`，携带编码器相对偏角、枪口惯性航向角速度、传感器年龄、有效标志和版本。底盘板结合本板 IMU
在本地计算跟随角速度。

| 字段                  | 类型    | 含义                              |
|-----------------------|---------|-----------------------------------|
| `relative_yaw_cdeg`   | int16   | 相对偏角，0.01°                   |
| `world_yaw_rate_ddps` | int16   | 枪口惯性航向角速度，0.1 °/s       |
| `encoder_age_ms`      | uint16  | 发布时编码器年龄，ms              |
| `imu_age_ms`          | uint16  | 发布时 EXAMEN 姿态年龄，ms        |
| `sequence`            | uint16  | 发布序号                          |
| `flags`               | uint8   | bit0 编码器有效，bit1 惯性反馈有效，bit2 yaw 闭环已投入 |
| `version`             | uint8   | 业务版本，必须为 1                |

总时效要求小于 30ms，其中发送排队最多 5ms，接收侧组包最多 10ms。

### 4.4 拨弹触发（话题 4，1 字节）

主题名 `feeder/command`，云台板发布，底盘板订阅，超时 100ms。`trigger` 取值：`Stop=0`、`Single=1`、`Continuous=2`。
底盘板在本地执行拨弹闭环、单发和堵转反转，控制帧为 `0x1FF`、反馈为 `0x205`；执行状态不跨板回传。云台板目前只发布
`Stop` 和 `Single`。

### 4.5 时序

- 心跳周期 100ms；300ms 没有有效链路帧判定离线。
- 云台板 `GimbalTask` 约每 10ms 发布一次上述四个主题。
- 底盘板 1kHz 任务每周期用 `SubGetMessageWithTick()` 取最新值和本板中断到达时刻。
- 命令、安全状态和拨弹触发超过 100ms 未刷新，底盘立即撤销输出。
- 跟随另外要求：跟随消息的三个标志位全部有效，传感器年龄加传输时间小于 30ms，并且本板 IMU 数据小于 20ms。
- 遥控掉线判定为 100ms。

## 5. 数据流

### 5.1 云台板：产生命令与安全状态

以下逻辑在 `gimbal.cpp` 的 `GimbalTask` 中执行，板间主题只在 `ENABLE_INTERBOARD` 为 true 时才注册和发布。

1. 遥控输入：右摇杆水平（通道 1）控制 yaw，右摇杆垂直（通道 2）控制 aim pitch；左摇杆垂直（通道 4）和水平（通道 3）
   是底盘前后、左右平移的输入。
2. 输出许可：控制周期有效时 `outputAllowed` 为真；各执行器再叠加 `safety::ShouldOutput()`（遥控在线且 `SWD` 不在
   DOWN）。yaw 另外要求 `SWD` 拨在 UP。
3. 底盘模式：没有输出许可时为 `Disabled`；`SWC` 在 DOWN 且 `SWD` 在 UP 时为 `FollowGimbal`；其余为 `NoFollow`。
4. 运行请求：有输出许可、`SWD` 不在 DOWN，并且 `SWC` 在 DOWN 或处于跟随模式。
5. 有运行请求时，`vx`、`vy` 取自左摇杆，去除 0.03 的死区后按 `kChassisMotionLimits.max_translation_mps` 缩放并量化为
   mm/s；偏航角速度指令为 0。
6. 每 10ms 发布 `chassis/command`、`chassis/safety`、`gimbal/yaw_follow` 和 `feeder/command`。
7. 摩擦轮就绪且遥控通道 5 非零时，`SWA` 每次变化触发一个 50ms 的 `Single` 脉冲，其余时间发布 `Stop`。
8. 主题注册失败只记录日志。

这意味着：**云台任务不运行或板间链路中断时，底盘收不到命令和安全状态，会在 100ms 内停机。**

### 5.2 底盘板：消费命令与安全状态

`chassis.cpp` 的 `Task()` 每周期执行：

1. 读取命令、安全状态、跟随反馈、拨弹触发四个主题，以及本板 IMU 姿态。
2. 检查时效：命令、安全状态、拨弹触发各 100ms；轮子和拨弹电机的反馈各 100ms；跟随反馈按 4.5 节的规则。
3. 安全许可要求同时满足：
   - 置位 `OutputEnabled | RcOnline | RunRequested`；
   - 清零 `EStopped | SwitchDown`。
   拨弹的许可不要求 `RunRequested`。
4. 各模式生成目标：
   - `Disabled`：停机；
   - `NoFollow` / `Direct`：直接使用命令中的 `vx`、`vy`、`yaw`；
   - `Spin`：平移使用命令，偏航角速度为 `6 + 3·sin(2π·0.2·t)` °/s；
   - `FollowGimbal`：把枪口坐标下的平移变换到车体坐标，按相对偏角、枪口航向角速度和本板 IMU 角速度计算跟随角速度。
5. 以下任一情况会停轮：控制周期异常、命令或安全状态超时、安全许可不满足、模式切换、跟随模式下 IMU 参考重建、控制帧
   入队失败、四轮反馈未就绪。
6. 发送四轮速度目标并发布轮速快照。
7. 收到新鲜的拨弹触发且安全许可满足时，在本地运行拨弹状态机；触发超时或安全许可不满足即停止拨弹。

底盘板不读取遥控，也不调用 `safety::ShouldOutput()`，它的全部运动许可来自云台板转发的安全状态。当前 `ENABLE_IMU=false`，
底盘板没有板载 IMU 数据，即使链路恢复，`FollowGimbal` 模式也会停轮。

## 6. 配置（当前值）

`Application/chassis/ChassisConfig.h`：

- 四轮 M3508：反馈 ID `0x201`..`0x204`，全部反向，减速比 17；轮半径 0.072m，轮心位于前后左右各 0.236m 处。
- 输出轴最大轮速 50 °/s；平移指令上限 25 m/s，偏航角速度上限 90 °/s；平移加速度 3 m/s²，偏航角加速度 45 °/s²。
- 跟随：死区 1°，角度增益 1.5/s，角速度修正增益 0.2，限速 8 °/s，加速度 15 °/s²。
- 自旋：偏置 6 °/s，幅值 3 °/s，频率 0.2Hz。
- 拨弹 M2006：反馈 `0x205`，控制帧 `0x1FF`；连发速度 6950 °/s，单发转动 1000.8°，堵转时以 5560 °/s 反转 100ms。

`Application/gimbal/GimbalConfig.hpp`：

- yaw：DM4310，FDCAN1，命令 ID 1，反馈 `0x002`，反向；编码器零点 3741，可连续旋转；控制帧 500Hz。
- aim pitch：DM4310，FDCAN3，命令 ID 3，反馈 `0x002`；编码器零点 893；行程限位当前关闭。
- 折叠 pitch：DM4340，FDCAN3，命令 ID 6，反馈 `0x007`；预设位置为折叠 7559、展开 5757，两端各留 7° 余量。
- 三轴均为 LQI 位置控制，转矩限幅 3 N·m；摇杆目标变化率 120 °/s。

`Modules/rc/FSi6xConfig.hpp`：遥控掉线判定 100ms。

## 7. UART7

- 云台板：`Robot.cpp` 传入 `gimbal::GetAimPitchControlSnapshot`，每 10ms 输出 aim pitch 轴 10 列：目标位置、实际位置、
  目标速度、实际速度、位置项转矩、速度项转矩、指令转矩、反馈转矩、编码器原始值、反馈有效标志。
- 该任务只接受一个快照提供者，再次调用创建函数不会生效；需要输出其他轴时要修改 `Robot.cpp` 中的调用。
- 底盘板：`GetTelemetrySnapshot()` 输出 FL、FR、BL、BR 四轮的目标转速、实际转速、反馈电流，共 12 列。

## 8. 构建与验证

```bash
cmake --preset Debug-Gimbal
cmake --build build/Debug-Gimbal --parallel

cmake --preset Debug-Chassis
cmake --build build/Debug-Chassis --parallel
```

- 2026-12-03 使用 `build/Debug-Gimbal` 和 `build/Debug-Chassis` 完成两板 Debug 编译链接。当时 `ENABLE_INTERBOARD=false`，
  打开后的构建和上板行为尚未验证。
- 未烧录、未接实车，未验证 CAN 波形、板间接线和遥控器行为。
- 宿主机测试见根目录 `README.md`。

## 9. 已知问题与风险

| 问题                               | 影响                                                       | 处理方向                                                   |
|------------------------------------|------------------------------------------------------------|------------------------------------------------------------|
| 板间链路在编译期关闭                | 底盘板收不到命令，轮子保持停止                             | 统一两端帧格式后打开 `ENABLE_INTERBOARD`                   |
| 两端链路帧格式不一致                | 帧格式不符的接收帧被丢弃，链路无法通信                     | 底盘板 FDCAN2 改为经典模式；云台板 FDCAN1 因 yaw 电机必须保持经典模式 |
| 板间线缆接在云台板哪一路控制器未经确认 | 如果不在 FDCAN1，需要同时调整 `INFANTRY_INTERBOARD_FDCAN` 和对应控制器的模式 | 上板前确认接线                                             |
| 跟随所依赖的传感器当前关闭          | `kYawUseExamen=false` 且 `ENABLE_IMU=false`，`FollowGimbal` 模式下底盘停轮 | 先用 `NoFollow` 联调，再按 `imu-yaw-follow.md` 标定        |
| 安全状态只由云台板产生              | 链路中断或云台任务停摆时，底盘在 100ms 后停机              | 当前的失效安全策略；需要本地降级时另行设计                 |
| 没有上电解锁防误触                  | 遥控在线且 `SWD` 不在 DOWN 就允许输出                      | 上电前把 `SWD` 放在 DOWN                                   |
| 拨弹只有单发，且没有状态回传        | 云台板不能发布连发，也无法确认底盘是否卡弹或完成单发       | 需要时扩展话题                                             |
| 底盘参数未实测                      | 轮速上限只有 50 °/s，方向和 PI 未核对                      | 按 `ChassisConfig.h` 上板核对                              |
| UART7 只输出一个轴                  | 云台板只输出 aim pitch 轴                                  | 需要其他轴时修改 `Robot.cpp` 的调用                        |
| 折叠 pitch 的预设位置和限位未记录实车核对结果 | 预设位置或限位可能与实物不符                | 上板核对零点、方向和行程                                   |

## 10. 关键文件

| 文件                                         | 作用                                   |
|----------------------------------------------|----------------------------------------|
| `Application/RobotConfig.hpp`                | 角色与模块开关                         |
| `Application/Robot.cpp`                     | 装配入口、UART7 路由                   |
| `Application/RobotCommand.hpp`              | 底盘命令、模式、安全状态、主题 ID 与超时 |
| `Application/remote_command.h`              | 遥控拨杆到底盘模式和运行请求的映射     |
| `Application/gimbal/gimbal.cpp`              | 板间主题发布、云台控制                 |
| `Application/chassis/chassis.cpp`            | 板间主题订阅、模式分发、四轮和拨弹控制 |
| `Application/chassis/ChassisConfig.h`        | 底盘硬件、运动限制、自旋参数           |
| `Application/gimbal/GimbalConfig.hpp`        | 云台 CAN、电机 ID、折叠 pitch 配置     |
| `Modules/communication/interboard.cpp`       | 板间任务、心跳、发送余量               |
| `Modules/communication/interboard_wire.h`    | FD 单帧与经典分片的线路格式            |
| `Core/Inc/board_can_config.h`                | 两板 CAN 模式、过滤器数量、位时序和板间控制器 |
| `CMakePresets.json`                          | 四个角色构建预设                       |
