# 达妙 MIT 接口

当前实现只保留 MIT 模式, 支持 `dm4310` 和 `dm4340` (两者使用同一组出厂协议量程)。接口见 `dmmotor.h`, 上层用法见
[Application/README.md](../../../Application/README.md)。

## 初始化 (非实车参数)

```cpp
MIT_Init_Config_s config{};
config.can_init_config.can_handle = /* 已配置为经典模式的 FDCAN 句柄 */;
config.can_init_config.master_id  = /* 电机 MIT 命令 ID, 1..15 */;
config.can_init_config.can_id     = /* 电机反馈帧的 CAN ID */;
config.controller_param_init_config.Kp = /* 已整定 MIT 刚度 */;
config.controller_param_init_config.Kd = /* 已整定 MIT 阻尼 */;
// protocol_limits 必须与该电机调试助手配置一致。
auto* motor = MITMotorInit(&config); // 默认停止，不发送使能。
```

- 静态实例池为 6 个电机; 型号为 `NONE` 或协议量程非法时 `MITMotorInit()` 返回 `nullptr`。
- 纯转矩模式下 Kp=Kd=0, 电机只用 T_ff; 量程仍必须正确, 否则转矩指令按比例失真。
- `control_period_ticks` 决定发送频率: 0 表示每次 `DMMotorTask()` 都发送; 取 N 时两次发送至少间隔 N 个系统 tick,
  被节流的那次调用返回 `true`。云台 yaw 当前取 2 (任务周期 1 ms, 即 500 Hz), 两根 pitch 轴取 0。

## 运行

设置参考值: `DMMotorSetMITAngle`(rad)、`DMMotorSetMITSpeed`(rad/s)、`DMMotorSetMITTorque`(N·m)。
`DMMotorTask()` 由上层每个控制周期调用一次, 对每个电机检查反馈并调用 `SendControl()` 发送控制帧。

- **使能**: `DMMotorEnable()` / `DMMotorEnableForFeedback()` 发送 `0xFC`。收到新的使能应答之前电机不算进入控制状态,
  默认发送零转矩 MIT 帧。云台 Yaw 等待首帧反馈时每 500 ms 先发清错，再发使能。收到有效反馈后开始发送 MIT 控制帧。
- **软件停止** `DMMotorStop()`: 清除参考值并发送全零 MIT 帧 (位置、速度、Kp、Kd、转矩均为 0), 不发送 `0xFD`。
- **硬件失能** `DMMotorDisable()`: 先执行软件停止, 再发送 `0xFD`。
- `0xFE` 保存位置零点 (`DMMotorCaliEncoder`), `0xFB` 清除错误 (`DMMotorClearError`); 两者只在电机处于停止状态时发送。
- **反馈超时**: 反馈超过 `feedback_timeout_ms` (默认 100 ms) 未更新、应答状态不是使能, 或使能等待超时, 电机锁存为
  停止并发送零转矩; 不会自动清错或恢复。控制帧入队失败同样锁存为停止。
- 初始化、命令设置及周期控制由一个任务串行访问, 反馈数据由 CAN 回调更新。

旧普通模式 PID、`PIDCalculate` / `PIDClear`、MCU 前馈指针和重复的 `DM_Motor_s` 接口均不再支持。
