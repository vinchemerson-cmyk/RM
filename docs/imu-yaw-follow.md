# 惯性稳枪与底盘跟随

实现日期：2026-11-08。云台板上的 EXAMEN 随 yaw 和枪管 pitch 一起运动；
2026-11-29 起 yaw 的航向角与角速度改由 EXAMEN 提供，底盘板仍使用本板 BMI088。

> **当前状态（2026-12-03）**：本文描述的功能目前都未启用。云台板 `kYawUseExamen=false`，yaw 使用电机编码器闭环；
> 两块板的 `ENABLE_IMU=false`，底盘板没有板载 BMI088 数据；板间链路 `ENABLE_INTERBOARD=false`。因此惯性稳枪和底盘跟随
> 暂不生效，相关代码路径保留。下文描述的是这些功能启用后的设计和操作。

## 行为与分工

正常 yaw 位置模式中，右摇杆水平输入改变枪口的惯性航向目标；松杆后保持目标航向。底盘转动时，yaw 电机反向补偿，底盘逐渐对齐枪口实际朝向。现有 LQI 仍计算 DM MIT 转矩；本次未切换到 LADRC，也未改变 pitch/折叠 pitch 的遥控映射。

云台板只生成操作者的速度请求、安全状态和云台实测状态。跟随角速度、枪口坐标到车体坐标的变换、四轮运动学、轮速 PI 都由底盘板执行。

```mermaid
flowchart LR
    R[遥控器] --> G[云台板：惯性航向目标 + LQI]
    I[枪管 EXAMEN：航向 + 角速度 / pitch] --> G
    G --> M[yaw 电机]
    E[yaw 绝对编码器：相对底盘偏角] --> S[云台实测状态 topic 3]
    G --> S
    R --> C[速度请求 + 安全状态 topic 1/2]
    C --> F[底盘板：偏角跟随 + 平移坐标变换]
    S --> F
    B[底盘 BMI088：实际航向角速度] --> F
    F --> W[四轮解算 + PI]
```

## 操作

安全许可沿用现有规则：遥控在线且 `SWD` 不在 DOWN 就允许输出，没有额外的上电解锁手势；`SWD` 拨到 DOWN 时撤销输出。

| 拨杆/输入 | 行为 |
|---|---|
| 左 DOWN、右 UP | FollowGimbal，同时满足底盘运行请求 |
| 跟随时右摇杆水平/垂直 | yaw 瞄准 / 原有 pitch 控制 |
| 跟随时左摇杆垂直/水平（通道 3/2） | 相对枪口的前后/左右平移 |
| 左 MIDDLE | 原有 NoFollow 运行映射（通道 1/0/2） |
| 双 DOWN | 急停，云台和底盘撤输出 |

跟随时不把右摇杆水平值作为底盘旋转命令。底盘跟随枪口的**实测偏角**，并使用枪口实测航向角速度前馈；不直接追逐云台目标角度。

## 坐标、反馈和控制

统一采用 x 前、y 左、z 上，俯视逆时针 yaw 为正。云台 yaw 使用枪口 EXAMEN 的 A3 欧拉帧；底盘板继续使用本板 BMI088 的安装矩阵和陀螺零偏。`ImuConfig.hpp` 的云台矩阵现在只影响 USB 姿态遥测，不再参与 yaw 控制；底盘矩阵仍参与跟随速度修正。

`EulerSample` 保存 EXAMEN 的 `roll_deg`、`pitch_deg`、`yaw_deg`（范围 ±180/±90/±180），以及连续 `heading_deg`、`heading_rate_dps`、`reference_epoch` 和 `tick`。A3 帧顺序为 Roll/Pitch/Yaw；yaw 从 ±180 展开为连续航向，角速度用相邻 200Hz 帧差分。EXAMEN 输出已经滤波，代码不再叠加额外低通。相邻帧跳变超过 90° 视为传感器重启/航向重设，递增 epoch 并重新锚定目标；`|pitch| >= 85°` 时停止航向控制，避免接近垂直时 yaw 无定义。

初次使能、EXAMEN 恢复、参考版本改变时，yaw 目标重新对齐当前航向；使能应答前保持零转矩。目标领先实际航向最多 30°，避免电机受阻后累积多圈目标。电机故障、使能失败或 CAN 入队失败锁存 yaw 停机，退出输出许可后才允许重新使能；不会自动清除电机故障。

编码器偏角为：

```text
relative_yaw = Wrap180(EncoderDelta(kYawZeroRaw, raw) * 360/8192
                      * reverse_sign * kYawMotorToHeadingSign)
```

`kYawZeroRaw` 必须对应枪口与底盘前方对齐。`kYawMotorReverse` 由驱动统一处理反馈和输出；`kYawMotorToHeadingSign` 再把驱动逻辑正方向映射到惯性航向正方向，作用于偏角和 LQI 输出。`kYawStickToHeadingSign` 仅修正遥控方向。13 位单圈计数从驱动已还原的连续位置计算，避免 MIT 的 25 rad 协议位置跨界引入假偏角。

底盘对偏角使用连续死区（默认 1°）、1.5/s 角度增益，叠加枪口实测航向角速度；再以本板 IMU 角速度进行增益 0.2 的速度修正。跟随限速 8°/s、加速度 15°/s²。当前轮输出轴限速只有 50°/s，纯旋转能力约 10.8°/s，因此使用较低的跟随上限。平移和旋转同时请求时，原有轮速统一缩放仍会降低跟随速度。

## 消息与时效

原 topic 1（10 字节命令）、topic 2（4 字节安全状态）布局不变；FollowGimbal 的 vx/vy 表示枪口坐标，其他模式表示底盘坐标。新增 topic 3：`gimbal/yaw_follow`，业务版本 1，固定 12 字节：

| 字段 | 类型 | 含义 |
|---|---|---|
| `relative_yaw_cdeg` | int16 | 相对偏角，0.01° |
| `world_yaw_rate_ddps` | int16 | 枪口实测惯性航向角速度，0.1°/s |
| `encoder_age_ms` | uint16 | 发布时编码器年龄，ms |
| `imu_age_ms` | uint16 | 发布时 EXAMEN 姿态年龄，ms |
| `sequence` | uint16 | 发布序号，供诊断 |
| `flags` | uint8 | 编码器有效、惯性反馈有效、yaw 闭环已投入 |
| `version` | uint8 | 业务版本，必须为 1 |

`Stabilized` 位表示闭环正在有效运行，不表示位置误差已经收敛。两板必须同时更新才能启用跟随；旧云台固件没有 topic 3 时，底盘跟随保持停止。

三种状态约每 10ms 发布。消息中心新增带时间戳接口：发送使用本板发布时间；接收桥使用本板 ISR 到达时间，经典 CAN 使用首片到达时间。应用取消息不刷新其年龄，不比较两板未同步的绝对 tick。

- 云台 yaw 的编码器与 IMU、本板底盘 IMU 均要求小于 20ms。
- 跟随消息要求三个位全部有效，并满足“传感器发布时年龄 + 本板收到后的年龄 + 10ms 传输余量 < 30ms”。
- topic 3 发送软件队列最多保留 5ms，接收软件队列/经典组包最多保留 10ms。
- 命令/安全状态仍按 100ms 超时；遥控掉线判定为 100ms。
- 跟随反馈或本板 IMU 失效时，底盘同时停止平移/旋转，清除跟随及速度斜坡。正常数据恢复后从零斜坡重新建立输出。模式切换、停机、底盘 IMU 参考重建也清除历史。

10ms 传输余量需要结合实物总线延迟核对；软件检查不能撤回已经进入 CAN 硬件 FIFO 的旧帧，也不提供失控总线条件下的严格端到端时间保证。

## 实物标定与验证范围

1. 确认底盘 BMI088 安装矩阵（正交且行列式 +1，静置检查重力方向）；确认 EXAMEN 随枪口转动，A3 帧按 Roll/Pitch/Yaw 解析，yaw 正方向与俯视逆时针一致，否则调整 `kExamenYawToHeadingSign`。
2. 对齐枪口和底盘前方，记录 yaw 的 `kYawZeroRaw`；手动旋转验证相对偏角正方向，再确认 `kYawMotorToHeadingSign` 与正转矩的作用方向一致。
3. 记录 EXAMEN 静止航向漂移与噪声，重新整定 yaw LQI；速度项现在来自 EXAMEN yaw 差分，原 BMI088 陀螺增益不能直接沿用。
4. 先验证松杆稳枪，再验证底盘朝偏角减小的方向转动，并检查俯仰运动不会引入错误 yaw。最后验证急停、丢帧和反馈超时。

云台 yaw 现在依赖 EXAMEN 的内部航向融合：若 EXAMEN 工作在 6 轴模式仍会缓慢漂移；9 轴模式可提供绝对航向，但电机和金属结构可能干扰磁力计。底盘板的 BMI088 仍只提供本板角速度，不能单独给出绝对航向。

软件验证使用 ARM GCC 15.2.1 完成两种板角色的 Debug 编译链接；主机 GCC 15.2.0 的 10 组测试覆盖 EXAMEN A3 三轴解析、±180° 展开与跳变重锚、参考重建、目标保持、跟随方向/限速/限加速度、消息时效/标志/线路编码、全部拨杆组合，以及使用真实 LQI/轮速规划代码的双机构耦合仿真。消息中心测试运行真实 C 实现，RTOS 临界区和时钟使用主机桩，不验证实际调度竞争。

```powershell
cmake -S tests -B build/imu-follow-tests -G Ninja '-DCMAKE_BUILD_TYPE=Debug'
cmake --build build/imu-follow-tests
ctest --test-dir build/imu-follow-tests --output-on-failure
```

本次同时修复了原工程的折叠 pitch 快照函数缺失、aim pitch 快照误写 yaw 快照、两种 pitch 控制反馈未缓存，以及初始化中没有定义的 `Buzzer_Task()` 调用，以完成两板构建和正确诊断。尚未烧录、未运行实车。
