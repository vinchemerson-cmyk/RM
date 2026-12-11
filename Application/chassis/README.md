# 底盘控制（已实现）

底盘模块只在底盘板装配（`INFANTRY_BOARD_GIMBAL=0`），使用 FDCAN1（经典 CAN）控制四台 M3508 和一台 M2006 拨弹电机。
当前板间链路在编译期关闭（`ENABLE_INTERBOARD=false`），底盘板收不到命令，轮子保持停止。板间协议见
[docs/dual-board-isolation.md](../../docs/dual-board-isolation.md)。

## 当前配置（`ChassisConfig.h`）

- 四轮 M3508：FL `0x203`、FR `0x202`、BL `0x204`、BR `0x201`，全部反向，总减速比 268:17。轮半径 0.0765 m，四个轮心位于车体
  前后、左右各 0.174 m 处，驱动方向与车体纵轴成 ±45°。
- 输出轴最大轮速 50 °/s；平移指令上限 25 m/s，偏航角速度上限 90 °/s；平移加速度 3 m/s²，偏航角加速度 45 °/s²。
- 轮速环 PI 按轮位独立配置（`kChassisWheels[].speed_pi`）。四轮初值为 `kp = 0.1`、`ki = 0.05`、`kd = 0`，输出限幅 ±4000。
- 自旋：偏置 6 °/s、幅值 3 °/s、频率 0.2 Hz。
- 跟随：死区 1°，角度增益 1.5/s，角速度修正增益 0.2，限速 8 °/s，加速度 15 °/s²。
- 拨弹 M2006：反馈 ID `0x205`，控制帧 `0x1FF` 的第一个槽位；速度环 `kp = 20`、`ki = 5`，角度环 `kp = 0.2`、`ki = 0.5`。

## 指令与安全

底盘板**不读遥控，也不运行本地安全任务**，由云台板经板间链路发布：

- 话题 1 `chassis/command`（10 字节）：`vx`、`vy`（mm/s）、`yaw`（0.1 °/s）、模式、保留字节、序号；
- 话题 2 `chassis/safety`（4 字节）：输出许可、遥控在线、急停、`SWD` 在 DOWN、运行请求五个标志位；
- 话题 3 `gimbal/yaw_follow`（12 字节）：云台相对偏角和枪口航向角速度，供跟随模式使用；
- 话题 4 `feeder/command`（1 字节）：`Stop`、`Single` 或 `Continuous`。底盘不回传拨弹状态。

`chassis::Init()` 在调度器启动前注册上述四个接收话题（仅当 `ENABLE_INTERBOARD` 为 true），任一注册失败时返回 false。
`Task()` 以 1 kHz 运行，每周期检查：

- 命令、安全状态、拨弹触发以及轮子和拨弹电机反馈的超时均为 100 ms；
- 跟随反馈要求三个标志位全部有效且总年龄小于 30 ms，本板 IMU 数据小于 20 ms；
- 安全许可要求 `OutputEnabled`、`RcOnline`、`RunRequested` 全部置位，`EStopped`、`SwitchDown` 全部清零。拨弹的许可
  不要求 `RunRequested`。

单轮反馈超时只撤该轮输出，反馈恢复后重新进入速度环。安全条件失效、模式切换、控制帧入队失败或无在线轮时，才执行 `StopWheels()`。里程计用能独立估算偏航的在线轮，暂时无法估算时，中档沿用最后航向，上档保留云台坐标平移并暂停偏航跟随。

## 四轮 PI 联调

`kChassisWheelTestEnabled=true` 时，SWC 上档和中档都直接执行车体系前后左右四种轮速组合，左摇杆取幅值较大的轴，回中主动制动。轮轴目标速度由 `kChassisWheelTestSpeedDps` 设置，当前为 120 °/s。将开关设为 `false` 后恢复下列坐标模式与运动学解算。

## 模式

在遥控在线且安全许可有效时，SWC 上档使用云台坐标系，上板 Yaw 编码器决定平移方向。中档使用地面坐标系，下板从在线轮编码器估算偏航，首次建立里程计时以车头方向为地面参考。下档启动正弦速度自旋，左摇杆仍控制车体系平移。上档和中档左摇杆回中时停止平移。

| 模式                  | 行为                                                                                     |
|-----------------------|------------------------------------------------------------------------------------------|
| `Disabled`            | 停机                                                                                     |
| `NoFollow` / `Direct` | 直接使用命令中的 `vx`、`vy`、`yaw`，坐标系为车体                                         |
| `Spin`                | 平移按云台坐标输入，下板用 Yaw 编码器转换。车身按 `kSpinBiasDps`、`kSpinAmplitudeDps` 和 `kSpinFrequencyHz` 生成正弦角速度。 |
| `FollowGimbal`        | 把枪口坐标下的平移变换到车体坐标，按云台相对偏角、枪口航向角速度和本板 IMU 角速度计算跟随角速度 |

### 下板 EXAMEN 接入

下板 USART1 使用 921600 baud、8N1、3.3 V TTL。EXAMEN TX 接下板 PA10（RX），EXAMEN RX 接下板 PA9（TX），共地，模块用稳定 5 V 供电。通过 EXAMEN 自身的安装映射将输出轴对齐为 X 向前、Y 向左、Z 向上。

固件自动订阅 200 Hz 的 A2 角速度和 A3 欧拉角。`FollowGimbal` 使用本板 A2/A3 计算航向角速度，任一帧过期或上板跟随数据无效时保持停轮。A2 的 Z 轴角速度也进入 `GetExternalMotionSample()`。直通/不跟随模式的纠偏增益 `kChassisYawRateCorrectionKp` 默认是零，实测方向后再调。

## 拨弹

`feeder::Controller` 在底盘板本地闭环：

- `Single`：由角度环控制拨盘转子转动 1000.8°；
- `Continuous`：由速度环维持 6950 °/s；
- 堵转反转：运动中转速低于 2000 °/s 且反馈电流原始值绝对值不低于 5000，并持续 100 ms 时，以 5560 °/s 反转 100 ms，
  然后回到之前的状态。

云台板当前只发布 `Stop` 和 `Single`，`Continuous` 没有遥控触发方式。

## UART7

`GetTelemetrySnapshot()` 输出 FL、FR、BL、BR 四轮的目标转速、实际转速、反馈电流，共 12 列；未初始化时为 0。

## 构建

```bash
cmake --preset Debug-Chassis
cmake --build build/Debug-Chassis --parallel
```

## 已知限制

- 底盘参数尚未实车核对。首次上板先检查四轮方向、轮速和电流限幅；当前输出轴轮速上限只有 50 °/s。
- 命令和安全状态完全依赖板间链路，链路或云台任务中断时，底盘在 100 ms 内停机。
- 板间链路当前关闭，并且云台板与底盘板上链路所在控制器的帧格式不一致，联调前需要先统一。
