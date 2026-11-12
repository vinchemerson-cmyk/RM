# 双板隔离与板间控制架构（当前实现）

> 工程：RoboMaster 步兵 H723（`infantry`）
> 分支：`全向`　更新日期：2026-11-08
> 本文描述当前代码的实际装配与控制链路，不是待实施计划。构建验证见第 8 节；尚未烧录实车。
> 惯性稳枪、跟随控制、标定和失效行为详见 [imu-yaw-follow.md](imu-yaw-follow.md)。

## 1. 一句话结论

板卡角色决定装配哪些模块；**云台板产生底盘速度指令与安全状态，经板间链路转发；底盘板只消费命令，不再依赖本地 DR16 或本地安全任务**。底盘运动的安全链因此跨越两块板，任何一侧超时都会在底盘侧停机。

## 2. 角色矩阵

| 开关 | 云台板（`INFANTRY_BOARD_GIMBAL=1`） | 底盘板（`=0`） | 说明 |
|---|---|---|---|
| `ENABLE_USB_SERIAL` | true | true | 两板保留 USB CDC |
| `ENABLE_IMU` | true | true | 底盘板保留姿态 |
| `ENABLE_RC` | true | false | DR16 只接云台板 |
| `ENABLE_SAFETY` | true | false | 安全状态由云台板产生并转发；底盘板不再运行本地安全任务 |
| `ENABLE_GIMBAL` | true | false | 云台 DM 电机只在云台板注册 |
| `ENABLE_SHOOT` | true | false | 双摩擦轮只在云台板；拨弹 M2006 在底盘板 |
| `ENABLE_CHASSIS` | false | true | 底盘 M3508 只在底盘板注册 |
| `ENABLE_ENCODER_UART7` | true | true | 云台板输出 aim pitch 轴快照；底盘板输出四轮十二通道 |
| `ENABLE_INTERBOARD` | true | true | 两板都启动板间任务 |
| `ENABLE_BUZZER` | 共享开关（当前 false） | 共享开关（当前 false） | 不按角色禁用 |

`RobotConfig.hpp` 由 `BoardRole` 派生 RC/SAFETY/GIMBAL/SHOOT/CHASSIS，并用 `static_assert` 锁定角色与开关的一致性。`Robot.cpp` 使用 `if constexpr` 装配；云台/发射/链路失败是致命的，底盘 `Init()` 失败只记录日志。

## 3. CAN 资源

| 控制器 | 云台板 | 底盘板 |
|---|---|---|
| FDCAN1 | FD，板间链路（`INFANTRY_INTERBOARD_FDCAN=1`） | CLASSIC，四轮 M3508 + 拨弹 M2006 |
| FDCAN2 | CLASSIC，双摩擦轮 | FD，板间链路（`INFANTRY_INTERBOARD_FDCAN=2`） |
| FDCAN3 | FD，云台 DM（`kGimbalCanHandle=&hfdcan3`） | CLASSIC，空闲 |

- 板间心跳：云台板发 `0x301` / 收 `0x302`；底盘板发 `0x302` / 收 `0x301`。
- 板间发送保留 **4 个 TX FIFO 槽**给同路电机；每 2ms 最多发 2 帧（含心跳）。
- FD 单帧格式为 4 字节头（topic/sequence/length/version `0xA1`）+ 最多 60 字节业务；经典 CAN 走 6 字节分片兼容路径。

## 4. 板间主题

消息中心是**最新值邮箱**，不提供确认/重放；执行层必须自行检查超时。

### 4.1 底盘速度指令（topic 1，10 字节）

主题名：`chassis/command`。发送侧云台板，接收侧底盘板。

| 字段 | 类型 | 单位/含义 |
|---|---|---|
| `com_vx_mmps` | int16 | 前向速度，mm/s；跟随模式相对枪口，其余相对车体 |
| `com_vy_mmps` | int16 | 左向速度，mm/s；坐标同 vx |
| `com_yaw_ddps` | int16 | 车体偏航角速度，0.1 °/s（°/s × 10） |
| `mode` | uint8 | `chassis::Mode` |
| `reserved` | uint8 | 发送方置 0，显式填充 |
| `sequence` | uint16 | 发送侧递增，仅用于诊断丢帧 |

`chassis::Mode`：`Disabled=0`、`NoFollow=1`、`FollowGimbal=2`、`Spin=3`、`Direct=4`。
命令超时：`kCommandTimeoutMs = 100ms`。

### 4.2 安全状态（topic 2，4 字节）

主题名：`chassis/safety`。云台板周期性发布，底盘板订阅。

| 字段 | 类型 | 含义 |
|---|---|---|
| `flags` | uint16 | 见下表 |
| `sequence` | uint16 | 发送侧递增 |

| 位 | 名称 | 来源 |
|---|---|---|
| bit0 | `kSafetyOutputEnabled` | 云台板 `safety::ShouldOutput()` |
| bit1 | `kSafetyRcOnline` | 云台板 `rc::IsOnline()` |
| bit2 | `kSafetyEStopped` | 云台板急停状态 |
| bit3 | `kSafetyBothDown` | 双拨杆 DOWN |
| bit4 | `kSafetyRunRequested` | 底盘运行拨杆请求 |

安全状态超时：`kSafetyTimeoutMs = 100ms`。

### 4.3 云台跟随反馈（topic 3，12 字节）

`gimbal/yaw_follow` 携带编码器相对偏角、枪口惯性航向角速度、传感器年龄、有效标志和业务版本。底盘结合本板 IMU 在本板计算跟随角速度。布局与时效规则见 [imu-yaw-follow.md](imu-yaw-follow.md)。

### 4.4 拨弹触发（topic 4，1 字节）

主题名：`feeder/command`。云台板发布，底盘板订阅；超时 100ms。

| 字段 | 类型 | 含义 |
|---|---|---|
| `trigger` | uint8 | `feeder::Trigger`：`Stop=0`、`Single`、`Continuous` |

底盘板本地执行拨弹闭环、单发/连发与堵转反转，使用反馈 `0x205` 和控制帧 `0x1FF`；执行状态不跨板回传。

### 4.5 时序

- 心跳 100ms；300ms 无有效链路帧判离线。
- 云台板 `GimbalTask` 约每 10ms 在控制/发送后发布命令、安全和跟随反馈。
- 底盘板 1kHz 任务每周期 `SubGetMessageWithTick()` 取最新值和本板 ISR 到达时间。
- 命令或安全状态超过 100ms 未刷新，底盘立即撤输出。
- 跟随另需有效的两板 IMU/yaw 编码器和已投入的 yaw 闭环，使用更严格的传感器时效检查。

## 5. 数据流

### 5.1 云台板：产生命令与安全状态

`gimbal.cpp` 在 `GimbalTask` 内：

1. 读取 RC，NoFollow 保留通道 1/0/2；FollowGimbal 使用左摇杆 3/2 平移，右摇杆瞄准。
2. 输出许可同时要求正常控制模式、周期有效、遥控在线和 `safety::ShouldOutput()`；运行请求允许左 MIDDLE 或有效跟随手势。
3. 左 DOWN、右 UP 选择 `FollowGimbal`；其余有输出许可时选择 `NoFollow`。Spin/Direct 尚无遥控触发入口。
4. 量化后 `PubPushMessage(chassis/command)`；同时把输出许可、RC 在线、急停、双 DOWN、运行请求打包为 `SafetyState` 发布。
5. 摩擦轮就绪（`shoot::WheelsReady()`）且左拨杆 UP 时，右拨杆 MIDDLE/DOWN 分别发布 `feeder::Trigger::Single/Continuous`，其余情况发布 `Stop`。
6. 只有 `interboard::RegisterTxTopic()` 和 `PubRegister()` 都成功的主题才会发布；失败只记录日志。

这意味着：**云台任务不运行（例如云台初始化失败）时，底盘收不到任何命令或安全状态，会在 100ms 内停机。**

### 5.2 底盘板：消费命令与安全状态

`chassis.cpp` 的 `Task()` 每周期：

1. `SubGetMessageWithTick()` 读取命令、安全和跟随状态，保留桥接层记录的本地 ISR 到达 tick。
2. `commandFresh` / `safetyFresh` 分别检查 100ms 超时。
3. 安全状态必须同时满足：
   - 置位 `OutputEnabled | RcOnline | RunRequested`；
   - 清零 `EStopped | BothDown`。
4. `ModeTargets()` 生成 planner 输入：
   - `Disabled`：停机；
   - `NoFollow` / `Direct`：使用命令中的 vx/vy/yaw；
   - `Spin`：平移仍用命令，yaw = `kSpinBiasDps + kSpinAmplitudeDps*sin(2π·f·t)`；
   - `FollowGimbal`：相对偏角跟随、枪口角速度前馈、底盘 IMU 速度修正，并转换枪口坐标平移。
5. 任一条件失败（时间异常、命令/安全超时、模式未实现、CAN 入队失败、四轮反馈未就绪）→ `StopWheels()`。
6. 发送四轮速度目标并发布轮速快照。
7. 收到新鲜的 `feeder/command` 且安全许可时，底盘本地运行 `feeder::Controller`，控制拨弹 M2006（反馈 `0x205`，控制帧 `0x1FF`）；触发超时或安全条件不满足即停止拨弹。

底盘板**不再读取 RC**，也不再调用 `safety::ShouldOutput()`；它的全部运动许可来自云台板转发的安全状态。

## 6. 底盘配置（当前值）

`Application/chassis/ChassisConfig.h`：

- `kChassisHardwareConfirmed = true`；
- 四轮 M3508：反馈 ID `0x201..0x204`，`reverse=true`，减速比 17；
- 输出轴最大轮速 50 °/s；
- 平移上限 5 m/s，yaw 上限 90 °/s，平移加速度 3 m/s²，yaw 加速度 45 °/s²；
- Spin：偏置 6 °/s，幅值 3 °/s，频率 0.2Hz（6±3 °/s）。

`Application/gimbal/GimbalConfig.hpp`：

- 云台 CAN 已切到 FDCAN3；
- aim pitch 反馈 `0x205`，yaw 反馈 `0x206`；
- folding pitch master `3`、反馈 `0x207`，`kEnableFoldingPitch=true`，随云台初始化注册；
- 折叠行程配置为 0..29°、7° 端点余量，但零点/方向与 min/max 计算尚未实车核对，启用前必须确认。

- 拨弹 M2006：底盘板 FDCAN1，反馈 ID `0x205`，控制帧 `0x1FF` 第一个槽位；底盘本地闭环、单发/连发与堵转反转。

`Modules/rc/rc.h`：遥控掉线判定为 **1000ms**。

## 7. UART7

- 云台板：`Robot.cpp` 当前传入 `gimbal::GetAimPitchControlSnapshot`，输出单轴八通道（目标/实际位置、目标/实际速度、位置项/速度项转矩、指令/反馈转矩）。
- 紧接着的 `GetYawControlSnapshot` 调用不会创建第二个任务：UART7 任务只接受一个 provider，因此 yaw 不会打印；折叠 pitch 的 provider 仍为注释。
- 底盘板：`GetTelemetrySnapshot()` 输出 FL/FR/BL/BR ×（目标轮速、实际轮速、反馈电流），共 12 列；未初始化时为 0。

## 8. 构建与验证

```bash
cmake --preset Debug-Gimbal
cmake --build build/Debug-Gimbal --parallel

cmake --preset Debug-Chassis
cmake --build build/Debug-Chassis --parallel
```

- `CMakeLists.txt` 使用 C++20，并 vendored `Middlewares/Third_Party/CMSIS-DSP-1.18.0`；Kalman 滤波器头文件已加入工程，但尚未接入控制回路。
- 本次核对使用 `build/verify-gimbal` / `build/verify-chassis` 完成链接验证；未烧录、未接实车、未验证 CAN 波形、UART7 接线或 DR16 行为。
- 2026-11-08 稳枪/跟随集成使用 `build/imu-follow-gimbal` / `build/imu-follow-chassis` 完成两板 Debug 链接，`build/imu-follow-tests` 完成 7 组主机测试；验证内容见跟随说明。

## 9. 已知问题与风险

| 问题 | 影响 | 处理方向 |
|---|---|---|
| 折叠 pitch 已启用，但零点/方向/限位未实测 | 0..29° 的 min/max 可能不可用，控制目标可能被拒绝或越界 | 先核对 `zero_raw`、方向与行程，再启用运动 |
| UART7 第二个 provider 无效 | 三轴快照均已发布，UART7 仍只输出首个 aim pitch provider | 需要多轴诊断时扩展任务或轮询切换 provider |
| 惯性 yaw 的安装方向和零偏尚未实测 | 稳枪和跟随的方向、漂移及增益仍需实车标定 | 按跟随说明核对 IMU 矩阵、编码器零点及控制方向 |
| 安全状态只由云台板产生 | 板间链路中断或云台任务停摆时，底盘在 100ms 后停机 | 这是当前失效安全策略；如需本地降级，需另行设计 |
| 拨弹 Trigger 无执行状态回传 | 云台无法确认底盘卡弹/单发完成 | 需要状态回传时新增 topic 或本地日志 |
| 未做实物验证 | 电机方向、CAN 时序、轮速 PI、UART7 接线均未确认 | 按 `ChassisConfig.h`/`GimbalConfig.hpp` 逐项上板核对 |

## 10. 关键文件

| 文件 | 作用 |
|---|---|
| `Application/RobotConfig.hpp` | 角色与模块开关 |
| `Application/Robot.cpp` | 装配入口、UART7 路由 |
| `Application/RobotCommand.hpp` | 底盘命令、模式、安全状态、主题 ID/超时 |
| `Application/gimbal/gimbal.cpp` | 命令/安全状态发布、云台控制 |
| `Application/chassis/chassis.cpp` | 命令/安全状态订阅、模式分发、四轮控制 |
| `Application/chassis/ChassisConfig.h` | 底盘硬件、运动限制、Spin 参数 |
| `Application/gimbal/GimbalConfig.hpp` | 云台 CAN、电机 ID、折叠 pitch 配置 |
| `Modules/communication/interboard.cpp` | 板间任务、心跳、TX FIFO 保留槽 |
| `Modules/communication/interboard.md` | 线路格式与主题说明 |
| `Core/Inc/board_can_config.h` | 两板 CAN 模式表与板间控制器 |
| `CMakePresets.json` | 四个角色构建预设 |
