# System Model Evidence — RM Infantry H723

> Scope: current working tree of `D:\Recovered-CDrive-Projects-2026-08-02\RM\infantry`
> Branch: `全向` · latest commit `9484160` · evidence date **2026-10-31**
> The worktree contains uncommitted changes. This model reflects the files as read on that date, not only the latest commit.
> Method: reverse-modeling from code, CubeMX configuration, build presets, and board documentation. Code is authoritative where docs disagree.

## 1. Evidence summary

- The repository is one source tree for two board roles: `INFANTRY_BOARD_GIMBAL=1` (gimbal board) and `=0` (chassis board). CMake injects the role into all C/C++ translation units; `RobotConfig.hpp` derives the application module set from it. `CMakeLists.txt:27-40`, `CMakePresets.json:13-44`, `Application/RobotConfig.hpp:26-69`.
- The gimbal image contains RC, safety, two-axis DM gimbal control, two friction wheels plus a feeder, IMU, interboard, UART7 telemetry, and USB CDC. The chassis image contains safety, chassis control (not assembled), IMU, interboard, UART7 telemetry, and USB CDC. `Application/Robot.cpp:52-116`.
- The current gimbal drive is **DM4310 MIT torque** on FDCAN1 FD, not the GM6020 path described in older README text. `Application/gimbal/GimbalConfig.hpp:45-62`, `Application/gimbal/gimbal.cpp:550-578`.
- FDCAN modes are role-specific: gimbal FDCAN1 FD / FDCAN2 classic / FDCAN3 FD; chassis FDCAN1 classic / FDCAN2 FD / FDCAN3 classic. The interboard endpoint uses gimbal FDCAN1 and chassis FDCAN2. `Core/Inc/board_can_config.h:37-55`, `Modules/communication/interboard.cpp:22-35`.
- The interboard implementation supports FD single frames and classic fragmentation, but the current tree registers no application TX topic; only heartbeat and link status are active. Chassis RX topic registration is unreachable because `chassis::Init()` fails before it. `Modules/communication/interboard.cpp:203-229`, `Application/chassis/chassis.cpp:256-307`.
- The chassis module is present but not assembled: hardware confirmation is false, all four wheel entries are empty, and `ValidateConfiguration()` returns false. `Application/chassis/ChassisConfig.h:16-49`, `Application/chassis/chassis.cpp:221-253`.
- The shoot module has a current feedback-ID collision: left friction wheel and feeder both declare `0x201`; the DJI driver rejects duplicate feedback IDs. `Application/shoot/ShootConfig.hpp:11-14`, `Modules/motor/dji/dji.cpp:297-300`.

## 2. Nodes

### 2.1 People and system boundary

| ID | Label | Type | State | Confidence | Evidence |
|---|---|---|---|---|---|
| `person.operator` | Robot Operator / 操作手 | actor | current | medium | DT7/DR16 chain and stick/switch semantics in `Modules/rc/rc.h:1-7,55-67`; control consumers in `Application/gimbal/gimbal.cpp:432-460`. Physical operator behavior is not directly observed. |
| `person.developer` | Firmware Developer / 开发者 | actor | current | medium | Build/flash/RTT instructions in `README.md:45-80`; probe config in `stm32h7_daplink.cfg`. |
| `system.infantry` | RM Infantry H723 Firmware / 步兵固件 | software system | current | high | `README.md:1-10`; `CMakeLists.txt:27-40`; `Application/RobotConfig.hpp:26-69`. |

### 2.2 Containers

| ID | Label | Type | State | Confidence | Evidence |
|---|---|---|---|---|---|
| `container.gimbal-fw` | Gimbal Board Firmware / 云台板固件 | container | current | high | Role switch and module set: `Application/RobotConfig.hpp:36-69`; assembly: `Application/Robot.cpp:52-116`; preset: `CMakePresets.json:13-28`. |
| `container.chassis-fw` | Chassis Board Firmware / 底盘板固件 | container | current | high | Role switch and module set: `Application/RobotConfig.hpp:36-69`; chassis init path: `Application/Robot.cpp:92-99`; preset: `CMakePresets.json:29-44`. |

### 2.3 Gimbal-board components

| ID | Label | Type | State | Confidence | Evidence |
|---|---|---|---|---|---|
| `comp.g.robot` | Robot Assembly / 整车装配 | component | current | high | `Application/Robot.cpp:45-120`. |
| `comp.g.rc` | RC Ingest / 遥控输入 | component | current | high | `Modules/rc/rc.cpp:24-41,93-105`; `Modules/rc/rc.h:34-37`. |
| `comp.g.safety` | Safety Interlock / 安全联锁 | component | current | high | `Modules/safety/safety.cpp:53-58,84-108,120-127`. |
| `comp.g.gimbal-control` | Gimbal Control / 云台控制 | component | current | high | `Application/gimbal/gimbal.cpp:72-76,413-473,550-578`; `Application/gimbal/GimbalConfig.hpp:45-50,59-62,92-96,161-167`. |
| `comp.g.shoot-control` | Shoot Control / 发射控制 | component | current, blocked at Init | high | `Application/shoot/shoot.cpp:17-19,59-113`; `Application/shoot/ShootConfig.hpp:9-26`. |
| `comp.g.interboard` | Interboard Link / 双板通信 | component | current, heartbeat only | high | `Modules/communication/interboard.cpp:18-35,203-229,251-294`; `Modules/communication/interboard.h:16-50`. |
| `comp.g.message-center` | Message Center / 消息中心 | component | current | high | `Modules/message_center/message_center.h:21-23,61-88`; `Modules/message_center/message_center.c:42-122`. |
| `comp.g.uart7` | UART7 Telemetry / 串口遥测 | component | current, pitch values zero | high | `Modules/communication/encoder_serial_task.cpp:13-49`; `Modules/communication/encoder_telemetry.h:114-169`; `Application/Robot.cpp:106-116`. |
| `comp.g.usb` | USB CDC Telemetry / USB 遥测 | component | current | high | `Modules/communication/usb_serial_task.cpp:29-33,56-100`. |
| `comp.g.imu` | IMU Task / 姿态采样 | component | current | high | `Modules/imu/ImuTask.cpp:26-77`; `BSP/imu/Bmi088.cpp:164-198,251-280`. |
| `comp.g.dm-driver` | DM MIT Driver / 达妙驱动 | component | current | high | `Modules/motor/dm/dmmotor.cpp:111-149,213-251`; `Modules/motor/dm/dmmotor.h:8-12,65`. |
| `comp.g.dji-driver` | DJI Motor Driver / DJI 驱动 | component | current | high | `Modules/motor/dji/dji.cpp:280-300,389-474`. |
| `comp.g.can-bsp` | CAN BSP / FDCAN 封装 | component | current | high | `BSP/can/can.h:42-44,66-147,149-180,185-213`; `BSP/can/can.cpp:11-25`. |
| `comp.g.usart-bsp` | USART BSP / 串口封装 | component | current | high | `BSP/usart/usartConfig.hpp:22-76`; `BSP/usart/usart.cpp:1-27`. |

### 2.4 Chassis-board components

| ID | Label | Type | State | Confidence | Evidence |
|---|---|---|---|---|---|
| `comp.c.robot` | Robot Assembly / 整车装配 | component | current | high | `Application/Robot.cpp:45-120`. |
| `comp.c.safety` | Safety Interlock / 安全联锁 | component | current, gate closed | high | `Modules/safety/safety.cpp:53-58,84-108,120-127`; no RC on chassis role: `Application/RobotConfig.hpp:52-55,67-68`. |
| `comp.c.chassis-control` | Chassis Control / 底盘控制 | component | not assembled | high | `Application/chassis/chassis.cpp:29-31,137-215,221-253,256-307`; `Application/chassis/ChassisConfig.h:16-20,31-49`. |
| `comp.c.interboard` | Interboard Link / 双板通信 | component | current, heartbeat only | high | `Modules/communication/interboard.cpp:203-229,251-294`; RX registration after validation: `Application/chassis/chassis.cpp:265-287`. |
| `comp.c.message-center` | Message Center / 消息中心 | component | current | high | `Modules/message_center/message_center.h:21-23,61-88`. |
| `comp.c.uart7` | UART7 Telemetry / 串口遥测 | component | current, values zero | high | `Modules/communication/encoder_serial_task.cpp:13-49`; `Modules/communication/encoder_telemetry.h:144-169`; `Application/Robot.cpp:112-115`. |
| `comp.c.usb` | USB CDC Telemetry / USB 遥测 | component | current | high | `Modules/communication/usb_serial_task.cpp:29-33,56-100`. |
| `comp.c.imu` | IMU Task / 姿态采样 | component | current, sensor population assumed | medium | `Modules/imu/ImuTask.cpp:26-77`; enabled on both roles by `Application/RobotConfig.hpp:45` and created in `Application/Robot.cpp:58-61`; physical IMU per board not proven. |
| `comp.c.dji-driver` | DJI Motor Driver / DJI 驱动 | component | current, no motors registered | high | `Modules/motor/dji/dji.cpp:280-300,389-474`; `Application/chassis/chassis.cpp:288-298`. |
| `comp.c.can-bsp` | CAN BSP / FDCAN 封装 | component | current | high | `BSP/can/can.h:42-44,66-147,149-180,185-213`. |
| `comp.c.usart-bsp` | USART BSP / 串口封装 | component | current | high | `BSP/usart/usartConfig.hpp:22-76`. |

### 2.5 External hardware and systems

| ID | Label | Type | State | Confidence | Evidence |
|---|---|---|---|---|---|
| `external.dt7` | DT7 Remote + DR16 Receiver / 遥控链路 | external system | current | high for protocol, medium for physical link | `Modules/rc/rc.h:1-7`; UART5 100 kbit/s 9-bit even parity in `Core/Src/usart.c:56-66`. |
| `external.gimbal-motors` | DM4310 Gimbal Motors / 云台电机 | external system | current, folding pitch disabled | high for configured IDs, medium for wiring | `Application/gimbal/GimbalConfig.hpp:45-62`; `Application/gimbal/gimbal.cpp:550-578`. |
| `external.shoot-motors` | M3508/M2006 Shoot Motors / 发射电机 | external system | current, feeder registration blocked | high for configuration, medium for wiring | `Application/shoot/ShootConfig.hpp:9-26`; `Application/shoot/shoot.cpp:102-113`. |
| `external.chassis-motors` | M3508/M2006 Chassis Motors / 底盘电机 | external system | not configured | unknown | `Application/chassis/ChassisConfig.h:31-49` has four empty wheel entries; `ChassisConfig.h:20` sets hardware confirmation false. |
| `external.bmi088` | BMI088 IMU / 六轴传感器 | external system | current, per-board population assumed | medium | SPI2 driver: `BSP/imu/Bmi088.cpp:164-198,251-280`; task enabled on both roles: `Application/RobotConfig.hpp:45`; pins in `infantry_H723.ioc:502,523,530,531-532`. |
| `external.usb-host` | USB CDC Host / 上位机 | external system | current | medium | `Modules/communication/usb_serial_task.cpp:35-100`; USB HS pins in `infantry_H723.ioc:478-480`. |
| `external.uart7-host` | UART7 Telemetry Host / 遥测上位机 | external system | current | medium | `Modules/communication/encoder_serial_task.cpp:20-49`; UART7 921600 8N1 in `Core/Src/usart.c:98-108`; pins in `infantry_H723.ioc:572-574`. |
| `external.rtt-probe` | SWD/RTT Debug Probe / 调试器 | external system | current | medium | `README.md:78-80`; OpenOCD config `stm32h7_daplink.cfg`. |

### 2.6 Physical buses and infrastructure

| ID | Label | Type | State | Confidence | Evidence |
|---|---|---|---|---|---|
| `infra.can-gimbal1` | Gimbal FDCAN1 — FD (no BRS), shared DM + interboard | bus | current | high for mode, medium for wiring | `Core/Inc/board_can_config.h:37-45`; `Core/Src/fdcan.c:28-66`; pins `infantry_H723.ioc:547-550`. |
| `infra.can-gimbal2` | Gimbal FDCAN2 — classic 1 Mbit/s, shoot bus | bus | current | high for mode, medium for wiring | `Core/Inc/board_can_config.h:37-42`; pins `infantry_H723.ioc:507-510`. |
| `infra.can-gimbal3` | Gimbal FDCAN3 — FD (no BRS), idle | bus | current, unused | high | `Core/Inc/board_can_config.h:40-42`; pins `infantry_H723.ioc:553-556`. |
| `infra.can-chassis1` | Chassis FDCAN1 — classic 1 Mbit/s, wheel bus | bus | current, no motors registered | high for mode, unknown for hardware | `Core/Inc/board_can_config.h:46-51`; `Application/chassis/ChassisConfig.h:16-20`. |
| `infra.can-chassis2` | Chassis FDCAN2 — FD (no BRS), interboard | bus | current | high for mode, medium for wiring | `Core/Inc/board_can_config.h:46-54`; `Modules/communication/interboard.cpp:22-35`. |
| `infra.can-chassis3` | Chassis FDCAN3 — classic 1 Mbit/s, idle | bus | current, unused | high | `Core/Inc/board_can_config.h:47-50`. |
| `infra.interboard-bus` | Board-to-board CAN FD link | bus | current, heartbeat only | medium | gimbal FDCAN1 ↔ chassis FDCAN2 per board table; 0x301/0x302 IDs in `Modules/communication/interboard.cpp:31-35`; physical harness unverified. |

## 3. Relationships

### 3.1 Context and container relationships

The DSL also contains a small set of system-level aggregate edges so the `SystemContext` view stays complete when containers are hidden; those aggregates are projections of the container-level relationships below, not new evidence.

| ID | From → To | Type | Protocol | Confidence | Evidence / notes |
|---|---|---|---|---|---|
| `edge.operator-dt7` | `person.operator` → `external.dt7` | uses | 2.4 GHz radio | medium | Physical operator behavior inferred from RC-driven control paths; not directly observed. |
| `edge.developer-probe` | `person.developer` → `external.rtt-probe` | uses | RTT / OpenOCD | medium | `README.md:78-80`; `stm32h7_daplink.cfg`. |
| `edge.dt7-gimbal` | `external.dt7` → `container.gimbal-fw` | sends | UART5 DBUS | high | `Modules/rc/rc.cpp:93-105`; `Core/Src/usart.c:56-66`. |
| `edge.gimbal-dm` | `container.gimbal-fw` → `external.gimbal-motors` | sends/receives | FDCAN1 FD | high code / medium wiring | DM MIT config: `Application/gimbal/GimbalConfig.hpp:45-62`; task: `Application/gimbal/gimbal.cpp:413-473,550-578`. |
| `edge.gimbal-shoot` | `container.gimbal-fw` → `external.shoot-motors` | sends/receives | FDCAN2 classic | high code / medium wiring | `Application/shoot/ShootConfig.hpp:9-26`; `Application/shoot/shoot.cpp:102-113`. |
| `edge.chassis-wheels` | `container.chassis-fw` → `external.chassis-motors` | sends/receives | FDCAN1 classic | low / not assembled | `Application/chassis/ChassisConfig.h:16-49`; `Application/chassis/chassis.cpp:256-307`; no wheel registered. |
| `edge.gimbal-bmi` | `container.gimbal-fw` → `external.bmi088` | reads | SPI2 DMA | high driver / medium population | `Modules/imu/ImuTask.cpp:40-77`; `BSP/imu/Bmi088.cpp:164-198,251-280`. |
| `edge.chassis-bmi` | `container.chassis-fw` → `external.bmi088` | reads | SPI2 DMA | medium / assumed | IMU enabled on both roles: `Application/RobotConfig.hpp:45`; actual sensor per board unverified. |
| `edge.gimbal-usb` | `container.gimbal-fw` → `external.usb-host` | sends | USB CDC | high code / medium host | `Modules/communication/usb_serial_task.cpp:56-100`. |
| `edge.chassis-usb` | `container.chassis-fw` → `external.usb-host` | sends | USB CDC | high code / medium host | Same task enabled on both roles: `Application/RobotConfig.hpp:44`. |
| `edge.gimbal-uart7` | `container.gimbal-fw` → `external.uart7-host` | sends | UART7 921600 | high code / current values zero | `Application/Robot.cpp:108-111` selects pitch provider; `gimbal.cpp:542-548` returns an unpublished snapshot. |
| `edge.chassis-uart7` | `container.chassis-fw` → `external.uart7-host` | sends | UART7 921600 | high code / current values zero | `Application/Robot.cpp:112-115`; chassis task absent, so snapshot is zero. |
| `edge.gimbal-chassis-301` | `container.gimbal-fw` → `container.chassis-fw` | sends | CAN FD | high code / medium wiring | TX ID 0x301 on gimbal, RX 0x302 on chassis: `Modules/communication/interboard.cpp:31-35`. |
| `edge.chassis-gimbal-302` | `container.chassis-fw` → `container.gimbal-fw` | sends | CAN FD | high code / medium wiring | TX ID 0x302 on chassis, RX 0x301 on gimbal: `Modules/communication/interboard.cpp:31-35`. |
| `edge.probe-gimbal` | `external.rtt-probe` → `container.gimbal-fw` | reads logs / flashes | SWD 1 MHz | medium | `README.md:78-80`; `stm32h7_daplink.cfg`. |
| `edge.probe-chassis` | `external.rtt-probe` → `container.chassis-fw` | reads logs / flashes | SWD 1 MHz | medium | Same toolchain; both roles share the debug interface. |

### 3.2 Gimbal-board component relationships

| ID | From → To | Type | Confidence | Evidence / notes |
|---|---|---|---|---|
| `edge.g.robot-assembly` | `comp.g.robot` → {`rc`, `safety`, `gimbal-control`, `shoot-control`, `interboard`, `uart7`, `usb`, `imu`} | starts | high | `Application/Robot.cpp:52-116`; compile-time selection via `RobotConfig.hpp:44-55`. |
| `edge.g.rc-safety` | `comp.g.rc` → `comp.g.safety` | provides state | high | `Modules/safety/safety.cpp:72-95`. |
| `edge.g.rc-gimbal` | `comp.g.rc` → `comp.g.gimbal-control` | provides stick state | high | `Application/gimbal/gimbal.cpp:432-460`. |
| `edge.g.rc-shoot` | `comp.g.rc` → `comp.g.shoot-control` | provides switch state | high | `Application/shoot/shoot.cpp:68-86`. |
| `edge.g.safety-gimbal` | `comp.g.safety` → `comp.g.gimbal-control` | gates output | high | `Application/gimbal/gimbal.cpp:432-435`; `Modules/safety/safety.cpp:104-108`. |
| `edge.g.safety-shoot` | `comp.g.safety` → `comp.g.shoot-control` | gates output | high | `Application/shoot/shoot.cpp:79-81`; `Modules/safety/safety.cpp:104-108`. |
| `edge.g.gimbal-dm` | `comp.g.gimbal-control` → `comp.g.dm-driver` | sends targets | high | `Application/gimbal/gimbal.cpp:211-324`. |
| `edge.g.dm-can` | `comp.g.dm-driver` → `comp.g.can-bsp` | sends/receives | high | `Modules/motor/dm/dmmotor.cpp:213-251`; `BSP/can/can.h:149-213`. |
| `edge.g.shoot-dji` | `comp.g.shoot-control` → `comp.g.dji-driver` | sends targets | high | `Application/shoot/shoot.cpp:87-92`. |
| `edge.g.dji-can` | `comp.g.dji-driver` → `comp.g.can-bsp` | sends/receives | high | `Modules/motor/dji/dji.cpp:389-474`. |
| `edge.g.inter-can` | `comp.g.interboard` → `comp.g.can-bsp` | sends/receives | high | `Modules/communication/interboard.cpp:74-115,203-229`. |
| `edge.g.inter-message` | `comp.g.interboard` ↔ `comp.g.message-center` | publishes/subscribes | high | `Modules/communication/interboard.cpp:117-168,170-201`; `Modules/message_center/message_center.h:61-88`. |
| `edge.g.uart7-gimbal` | `comp.g.uart7` → `comp.g.gimbal-control` | reads provider | high, provider unwritten | `Application/Robot.cpp:110`; `Application/gimbal/gimbal.cpp:542-548`. |
| `edge.g.uart7-usart` | `comp.g.uart7` → `comp.g.usart-bsp` | transmits | high | `Modules/communication/encoder_serial_task.cpp:20-49`. |
| `edge.g.rc-usart` | `comp.g.rc` → `comp.g.usart-bsp` | registers RX | high | `Modules/rc/rc.cpp:93-105`; `BSP/usart/usartConfig.hpp:66-76`. |
| `edge.g.usb-imu` | `comp.g.usb` → `comp.g.imu` | reads attitude | high | `Modules/communication/usb_serial_task.cpp:65-96`; `Modules/imu/ImuTask.cpp:90-100`. |

### 3.3 Chassis-board component relationships

| ID | From → To | Type | Confidence | Evidence / notes |
|---|---|---|---|---|
| `edge.c.robot-assembly` | `comp.c.robot` → {`safety`, `chassis-control`, `interboard`, `uart7`, `usb`, `imu`} | starts | high | `Application/Robot.cpp:54-116`; chassis failure is non-fatal at `Robot.cpp:92-99`. |
| `edge.c.robot-chassis` | `comp.c.robot` → `comp.c.chassis-control` | calls Init | high, returns false | `Application/chassis/chassis.cpp:256-269`; validation fails at `223-231`. |
| `edge.c.safety-chassis` | `comp.c.safety` → `comp.c.chassis-control` | gates output | high, always false | `Modules/safety/safety.cpp:104-108`; no RC on chassis role: `Application/RobotConfig.hpp:52-55,67-68`. |
| `edge.c.chassis-dji` | `comp.c.chassis-control` → `comp.c.dji-driver` | sends targets | high, task not created | `Application/chassis/chassis.cpp:190-202`; task creation guarded at `299-305`. |
| `edge.c.dji-can` | `comp.c.dji-driver` → `comp.c.can-bsp` | sends/receives | high, no motors registered | `Application/chassis/chassis.cpp:288-298`; `Modules/motor/dji/dji.cpp:280-300`. |
| `edge.c.inter-can` | `comp.c.interboard` → `comp.c.can-bsp` | sends/receives | high | `Modules/communication/interboard.cpp:203-229,251-294`. |
| `edge.c.inter-message` | `comp.c.interboard` ↔ `comp.c.message-center` | publishes/subscribes | high | `Modules/communication/interboard.cpp:117-168`; `Modules/message_center/message_center.h:61-88`. |
| `edge.c.uart7-chassis` | `comp.c.uart7` → `comp.c.chassis-control` | reads provider | high, values zero | `Application/Robot.cpp:114`; `Application/chassis/chassis.cpp:321-335`. |
| `edge.c.uart7-usart` | `comp.c.uart7` → `comp.c.usart-bsp` | transmits | high | `Modules/communication/encoder_serial_task.cpp:62-69`. |
| `edge.c.usb-imu` | `comp.c.usb` → `comp.c.imu` | reads attitude | high | `Modules/communication/usb_serial_task.cpp:65-96`. |

## 4. Runtime and task boundaries

| Task | Role | Priority | Period / wakeup | Stack | Current state | Evidence |
|---|---|---|---|---|---|---|
| `defaultTask` | both | Normal | 1 ms idle loop; initializes USB device | 4096 B | created | `Core/Src/freertos.c:53-57,117-127`. |
| `RCTask` | gimbal | AboveNormal | 1 ms poll; DBUS parse happens in UART5 ISR | 2048 B | created | `Modules/rc/rc.cpp:19-21,24-48,93-105`; `Modules/rc/rc.h:37`. |
| `SafetyTask` | both | AboveNormal | 1 ms | 1024 B | created | `Modules/safety/safety.cpp:53-58,84-108,120-127`; `Modules/safety/safety.h:22`. |
| `ImuTask` | both | AboveNormal | ~2 ms / 500 Hz | 3072 B | created | `Modules/imu/ImuTask.cpp:26-30,40-77`. |
| `InterboardTask` | both | AboveNormal | 2 ms poll | 2048 B | created; heartbeat only | `Modules/communication/interboard.cpp:18-21,49-51,203-229,284-294`. |
| `GimbalTask` | gimbal | High | 1 ms; DM MIT TX every second cycle / 500 Hz | 2048 B | created, scheduler may not start | `Application/gimbal/gimbal.cpp:72-76,413-473,575-578`; `Modules/motor/dm/dmmotor.h:12`. |
| `ShootTask` | gimbal | High | 1 ms | 3072 B | not created in current tree | `Application/shoot/shoot.cpp:17-19,59-99,102-113`; duplicate 0x201 reaches `Error_Handler()` at `109-110`. |
| `ChassisTask` | chassis | High | 1 ms planned | 2048 B | not created | `Application/chassis/chassis.cpp:29-31,137-215,299-305`; validation returns false at `221-253`. |
| `EncoderSerialTask` | both | Normal | 10 ms | 2048 B | created | `Modules/communication/encoder_serial_task.cpp:13-17,20-49`; `kPrintPeriodMs=10` at line 16. |
| `UsbSerialTask` | both | Normal | ~10 ms / 100 Hz | 2048 B | created | `Modules/communication/usb_serial_task.cpp:29-33,56-100`. |
| `Bmi088HeaterTask` | both | BelowNormal | ~1.3 s | 2048 B | not integrated | `Modules/imu/Bmi088Heater.cpp:27-31,145`; no call from `InfantryInit()`. |
| `BuzzerTask` | both | Normal | 1 s on/off | 1024 B | disabled | `Modules/BUZZER/buzzer_task.cpp:26-31,68`; `Application/RobotConfig.hpp:49`. |

### Interrupt contexts

| Source | Handler path | Downstream | Evidence |
|---|---|---|---|
| UART5 DMA+Idle | USART BSP → `rc::OnReceive` | DBUS parse into `rc::RC` snapshot | `Modules/rc/rc.cpp:24-41`; `BSP/usart/usart.cpp:17-21`. |
| FDCAN1 RX FIFO0/1 | `CAN_::fifoxCallBack` | DM feedback or DJI feedback, depending on role; interboard RX queue on gimbal | `BSP/can/can.cpp:11-25`; `BSP/can/can.h:185-213`. |
| FDCAN2 RX FIFO0/1 | `CAN_::fifoxCallBack` | DJI shoot feedback on gimbal; interboard RX queue on chassis | Same. |
| SPI2 DMA complete/error | `Bmi088` HAL callbacks | release semaphore / wake `ImuTask` | `BSP/imu/Bmi088.cpp:323-346`. |
| USB CDC OUT | `CDC_Receive_HS` | re-arm receive; no echo | `USB_DEVICE/App/usbd_cdc_if.c`; `Modules/communication/usb_serial_task.cpp:35-40`. |

## 5. Peripheral and protocol mapping

| Peripheral | Role mapping | Electrical / protocol facts | Evidence |
|---|---|---|---|
| FDCAN1 | gimbal: FD, shared DM MIT + interboard; chassis: classic, chassis wheels | Pins PD0/PD1; gimbal 8 standard filters; chassis 8 standard filters. | `Core/Inc/board_can_config.h:37-55`; `infantry_H723.ioc:547-550`; `Core/Src/fdcan.c:77-125`. |
| FDCAN2 | gimbal: classic, shoot; chassis: FD, interboard | Pins PB5/PB6; gimbal 4 filters; chassis 4 filters. | `Core/Inc/board_can_config.h:37-55`; `infantry_H723.ioc:507-510`. |
| FDCAN3 | gimbal: FD idle; chassis: classic idle | Pins PD12/PD13; no module registers. | `Core/Inc/board_can_config.h:37-55`; `infantry_H723.ioc:553-556`. |
| UART5 | gimbal only | 100000 baud, 9-bit, even parity (8E1), RX DMA+Idle; PC12/PD2. | `Core/Src/usart.c:56-66`; `infantry_H723.ioc:525,562`. |
| UART7 | both | 921600 8N1, TX-only in current telemetry task; PE7/PE8. | `Core/Src/usart.c:98-108`; `infantry_H723.ioc:572-574`; `Modules/communication/encoder_serial_task.cpp:22-29`. |
| SPI2 | both | BMI088, DMA, two chip selects: PC0 (ACC), PC3_C (GYRO); PB13/PC1/PC2_C. | `BSP/imu/Bmi088.cpp:100-110,251-280`; `infantry_H723.ioc:502,513-514,523,530-532`. |
| USB OTG HS | both | CDC device, PA11/PA12. | `USB_DEVICE/App/usbd_cdc_if.c`; `infantry_H723.ioc:478-480`. |
| TIM3 CH4 | not active | BMI088 heater PWM path exists but task is not integrated. | `Modules/imu/Bmi088Heater.cpp:104-107`; `Modules/imu/Bmi088Heater.h:3`. |
| TIM12 CH2 | disabled | Buzzer PWM; `ENABLE_BUZZER=false`. | `BSP/BUZZER/BUZZER.cpp:22-50`; `Application/RobotConfig.hpp:49`. |
| SPI6, UART8/9, USART1/10, TIM8 | initialized, no application consumer found | CubeMX initializes them in `main.c`; no module registration found by source search. | `Core/Src/main.c:99-115`; source search for handles. |

## 6. Assumptions, unknowns, and validation gaps

| Topic | State | Why it matters | Evidence |
|---|---|---|---|
| Physical interboard harness | unknown / medium | Code maps gimbal FDCAN1 to chassis FDCAN2; transceiver capability, termination, and actual wiring are not proven. | `Core/Inc/board_can_config.h:37-55`; `docs/dual-board-isolation.md:27-36`. |
| BMI088 population per board | assumed | `ENABLE_IMU=true` on both roles, but physical sensor count/population is not documented in code. | `Application/RobotConfig.hpp:45`; `Modules/imu/ImuTask.cpp:40-77`. |
| Motor IDs, directions, zero offsets, travel | partially configured | Config values exist, but many are marked TODO or unverified; DM feedback IDs reuse old DJI records. | `Application/gimbal/GimbalConfig.hpp:58-62,92-96`; `Application/chassis/ChassisConfig.h:31-49`; `Application/shoot/ShootConfig.hpp:12-17`. |
| Chassis wheel hardware | unconfigured | All four `kChassisWheels` entries are empty; `kChassisHardwareConfirmed=false`; no wheel motor can register. | `Application/chassis/ChassisConfig.h:16-49`; `Application/chassis/chassis.cpp:221-253`. |
| Shoot feeder ID collision | current blocker | Left friction `0x201` and feeder `0x201`; DJI driver rejects duplicate feedback IDs; `shoot::Init()` calls `Error_Handler()`. Runtime not observed in this session. | `Application/shoot/ShootConfig.hpp:11-14`; `Modules/motor/dji/dji.cpp:297-300`; `Application/shoot/shoot.cpp:105-110`. |
| UART7 gimbal source | current behavior | `Robot.cpp` selects `gimbal::GetPitchControlSnapshot`; that snapshot is never written, so the eight pitch channels are zero. `GetYawControlSnapshot` is published but unused. | `Application/Robot.cpp:110`; `Application/gimbal/gimbal.cpp:408-410,534-548`. |
| Interboard application topics | incomplete | No `RegisterTxTopic` call exists; chassis RX registration occurs after chassis validation, which currently fails. Only heartbeat and link status are active. | Source search for `RegisterTxTopic`; `Application/chassis/chassis.cpp:265-287`; `Modules/communication/interboard.cpp:251-294`. |
| Chassis role without RC | current behavior | `ENABLE_RC=false` on chassis role; even if the chassis task existed, `remoteValid` would be false and `ShouldOutput()` would remain false. | `Application/RobotConfig.hpp:52-55,67-68`; `Application/chassis/chassis.cpp:164-173`; `Modules/safety/safety.cpp:104-108`. |
| Build evidence | not validated as a working image | `build/Debug-Gimbal` and `build/Debug-Chassis` contain no ELF; existing `build/verify-*` ELFs were configured with a command-line `-DkWheelMaxSpeedDps=0.0F` macro. No source definition exists. This model does not claim a successful current build. | `build/Debug-Gimbal/CMakeCache.txt`; `build/verify-gimbal/CMakeCache.txt:59,82`; `Application/chassis/ChassisConfig.h:55-87`. |
| Documentation drift | known | README/Application README/Modules README still describe GM6020, a dedicated interboard RX handler, 50 ms UART7 output, and yaw UART7 output; current code uses DM4310, shared CAN registration, 10 ms output, and pitch provider. | `README.md:33-43`; `Application/README.md:46-60`; `Modules/README.md:8-22,107-110`; current code refs above. |
| Real-time behavior | unknown | Task periods and priorities are declared, but jitter, bus load, and worst-case latency were not measured. | Task table above; no runtime telemetry captured. |
| Referee system, LED, power management | absent | No module or init call found; README lists referee system and LED as TODO. | `README.md:105-113`; source tree has no referee/LED module. |

## 7. Source index

| File | Role in this model |
|---|---|
| `Application/RobotConfig.hpp` | Board role and compile-time module selection. |
| `Application/Robot.cpp` | Task/module assembly and UART7 provider selection. |
| `Core/Inc/board_can_config.h` | Per-role FDCAN modes and board-to-board controller selection. |
| `Core/Src/fdcan.c` | Applies board CAN configuration before HAL init. |
| `Modules/communication/interboard.cpp` | Heartbeat, topic bridge, FD/classic wire handling. |
| `Application/gimbal/gimbal.cpp`, `GimbalConfig.hpp` | DM4310 LQI control and gimbal task. |
| `Application/shoot/shoot.cpp`, `ShootConfig.hpp` | DJI friction/feeder control and IDs. |
| `Application/chassis/chassis.cpp`, `ChassisConfig.h` | Chassis task, validation, and incomplete hardware config. |
| `Modules/rc/rc.cpp`, `Modules/safety/safety.cpp` | Remote ingest and output interlock. |
| `Modules/imu/ImuTask.cpp`, `BSP/imu/Bmi088.cpp` | BMI088 sampling and attitude estimation. |
| `Modules/communication/encoder_serial_task.cpp`, `encoder_telemetry.h` | UART7 telemetry formats. |
| `Modules/communication/usb_serial_task.cpp` | USB CDC attitude telemetry. |
| `Modules/motor/dm/dmmotor.cpp`, `Modules/motor/dji/dji.cpp` | Motor protocol drivers. |
| `BSP/can/can.h`, `BSP/can/can.cpp` | Shared FDCAN registration, filtering, ISR routing. |
| `Core/Src/main.c`, `Core/Src/freertos.c`, `Core/Inc/FreeRTOSConfig.h` | Peripheral init, RTOS startup, tick/heap configuration. |
| `CMakeLists.txt`, `CMakePresets.json` | Single-source-tree role build and output directories. |
