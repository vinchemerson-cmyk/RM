# System Model Summary — RM Infantry H723

> Historical snapshot: this model records 2026-10-31. Current IMU yaw stabilization and chassis follow behavior (2026-11-08) is documented in [imu-yaw-follow.md](../imu-yaw-follow.md); current board assembly is in [dual-board-isolation.md](../dual-board-isolation.md).

> Current-state architecture of the working tree on branch `全向`, evidence date **2026-10-31**.
> Skill: `system-modeler` + `c4model` for C4 views; `graphviz` for the task and FDCAN views.
> Canonical model: [`system-model.structurizr.dsl`](system-model.structurizr.dsl) · Evidence: [`system-model.evidence.md`](system-model.evidence.md)

## 1. Scope and reading order

This is a **current-state** model of the firmware and its directly connected hardware. It does not describe a target architecture and does not propose fixes.

Read in this order:

1. [`system-context.structurizr.dsl`](system-context.structurizr.dsl) — the system boundary, operator, and external hardware.
2. [`system-model.structurizr.dsl`](system-model.structurizr.dsl) → `SystemContext`, `Containers`, `GimbalComponents`, `ChassisComponents`.
3. [`task-topology.dot`](task-topology.dot) — FreeRTOS tasks, ISRs, shared state, and current blocked/absent paths.
4. [`can-topology.dot`](can-topology.dot) — per-board FDCAN controllers, bus modes, motor IDs, and the board-to-board link.
5. [`system-model.evidence.md`](system-model.evidence.md) — node/edge sources, confidence, and validation gaps.

## 2. What the system is

One source tree produces two role-specific firmware images for an STM32H723VGT6-based RoboMaster infantry robot:

- **Gimbal board** (`INFANTRY_BOARD_GIMBAL=1`): remote control, safety, two-axis DM4310 gimbal, two M3508 friction wheels plus an M2006 feeder, BMI088 IMU, interboard link, UART7 telemetry, USB CDC.
- **Chassis board** (`INFANTRY_BOARD_GIMBAL=0`): safety, four-wheel chassis module (not yet assembled), BMI088 IMU, interboard link, UART7 telemetry, USB CDC.

The two images share application, module, BSP, HAL, and FreeRTOS code. The role is selected at compile time; it is not a runtime mode. `CMakeLists.txt:27-40`, `Application/RobotConfig.hpp:36-69`.

## 3. Context and container view

The operator uses a DT7 remote; a DR16 receiver sends 18-byte DBUS frames to the gimbal board over UART5. The gimbal board drives the gimbal and shoot motors; the chassis board is intended to drive four omni wheels. Both board images enable BMI088 sampling, USB CDC telemetry, UART7 telemetry, safety, and interboard; the per-board IMU population is assumed.

### Role matrix

| Concern | Gimbal board (`=1`) | Chassis board (`=0`) |
|---|---|---|
| Remote input | UART5 DR16/DBUS | none (`ENABLE_RC=false`) |
| Safety gate | `SafetyTask` + RC state | `SafetyTask`; no RC, so gate stays closed |
| Gimbal motors | DM4310 yaw + aim pitch on FDCAN1 FD; folding pitch disabled | none |
| Shoot motors | 2x M3508 + 1x M2006 on FDCAN2 classic; feeder registration currently blocked | none |
| Chassis motors | none | 4x M3508/M2006 on FDCAN1 classic; not registered |
| IMU | BMI088 on SPI2 DMA | BMI088 on SPI2 DMA (population assumed) |
| Interboard | FDCAN1 FD; TX `0x301`, RX `0x302` | FDCAN2 FD; TX `0x302`, RX `0x301` |
| UART7 | eight pitch channels; currently zero because the pitch snapshot is not published | twelve wheel channels; zero while chassis task is absent |
| USB CDC | Roll/Pitch/Yaw at ~100 Hz | Roll/Pitch/Yaw at ~100 Hz |
| FDCAN3 | FD, idle | classic, idle |

## 4. Key runtime paths

### Gimbal board

```
DT7 → DR16 → UART5 ISR → rc::Snapshot
                              ├─ SafetyTask (1 kHz) → ShouldOutput()
                              ├─ GimbalTask (1 kHz) → LQI torque
                              │     → DMMotorTask (every 2nd cycle / 500 Hz)
                              │     → FDCAN1 FD → DM4310 yaw / aim pitch
                              └─ ShootTask (1 kHz) → DJI speed/current PI
                                    → FDCAN2 classic 0x200 → M3508 / M2006

BMI088 → SPI2 DMA → ImuTask (~500 Hz) → attitude → USB CDC (~100 Hz)
Pitch snapshot provider (never written; the published yaw snapshot is unused) → EncoderSerialTask (10 ms) → UART7
InterboardTask (2 ms) → FDCAN1 FD → 0x301/0x302 heartbeat (application topics not registered)
```

The gimbal task calls `DMMotorTask()` every 1 ms, but the DM driver divides by two (`DM_TASK_CYCLE=2`), so MIT frames are nominally 500 Hz. The LQI controller runs at 1 kHz. `Modules/motor/dm/dmmotor.h:12`, `Application/gimbal/gimbal.cpp:464-469`.

> Static code path: `shoot::Init()` rejects the duplicate feeder feedback ID and calls `Error_Handler()` before `osKernelStart()`. The control chain above is the **intended** runtime path; the current gimbal image is not observed reaching the scheduler.

### Chassis board

```
SafetyTask (1 kHz, no RC → ShouldOutput() false)
ChassisTask (1 kHz, not created: Init() fails validation)
  → planner / four-wheel speed PI → 0x200 → FDCAN1 classic → absent wheel motors

BMI088 → SPI2 DMA → ImuTask → USB CDC
InterboardTask (2 ms) → FDCAN2 FD → heartbeat only
EncoderSerialTask (10 ms) → UART7 twelve channels (zeros)
```

`chassis::Init()` validates hardware configuration, finds `kChassisHardwareConfirmed=false` and empty wheel entries, logs, and returns false. `InfantryInit()` treats that as non-fatal so IMU, UART7, USB, safety, and interboard still start. `Application/chassis/chassis.cpp:221-253,256-307`, `Application/Robot.cpp:92-99`.

## 5. Bus topology

| Board | Controller | Mode | Connected software | Devices / IDs |
|---|---|---|---|---|
| Gimbal | FDCAN1 | FD (no BRS) | DM driver + interboard share one `CAN_<Fdcan>` backend | DM yaw master 2 / feedback `0x206`; DM aim pitch master 1 / feedback `0x205`; interboard `0x301`/`0x302` |
| Gimbal | FDCAN2 | classic 1 Mbit/s | DJI driver | M3508 left `0x201`, right `0x202`; M2006 feeder also declares `0x201` and is rejected |
| Gimbal | FDCAN3 | FD (no BRS) | none | idle |
| Chassis | FDCAN1 | classic 1 Mbit/s | DJI driver (no instances) | four wheel entries empty; no IDs registered |
| Chassis | FDCAN2 | FD (no BRS) | interboard | `0x302`/`0x301` heartbeat and topics |
| Chassis | FDCAN3 | classic 1 Mbit/s | none | idle |

The code's logical mapping is `gimbal FDCAN1 ↔ chassis FDCAN2`. The actual transceiver, termination, and harness are **not proven by code** and are marked medium confidence. `Core/Inc/board_can_config.h:37-55`, `Modules/communication/interboard.cpp:22-35`.

## 6. Current-state limitations captured by the model

These are observations, not recommendations:

1. **Gimbal boot path is blocked by shoot registration.** Left friction wheel and feeder both use `0x201`; the DJI driver rejects duplicate feedback IDs; `shoot::Init()` calls `Error_Handler()` before the scheduler starts. `Application/shoot/ShootConfig.hpp:11-14`, `Modules/motor/dji/dji.cpp:297-300`, `Application/shoot/shoot.cpp:105-110`.
2. **Chassis is present but not assembled.** Hardware confirmation is false, wheel entries are empty, and the chassis task is not created. `Application/chassis/ChassisConfig.h:16-49`, `Application/chassis/chassis.cpp:256-307`.
3. **UART7 gimbal telemetry is currently zero.** `Robot.cpp` selects `gimbal::GetPitchControlSnapshot`, but that snapshot is never written; the published yaw snapshot is unused. `Application/Robot.cpp:110`, `Application/gimbal/gimbal.cpp:408-410,534-548`.
4. **Interboard carries heartbeat, not application commands.** No `RegisterTxTopic` call site was found; chassis RX registration happens only after chassis validation, which currently fails. `Modules/communication/interboard.cpp:296-299`, `Application/chassis/chassis.cpp:265-287`.
5. **Chassis has no local RC.** Even if the chassis task were created, `remoteValid` and `ShouldOutput()` would remain false. `Application/RobotConfig.hpp:52-55`, `Application/chassis/chassis.cpp:164-173`.
6. **Physical facts are not fully verified.** DM feedback IDs reuse old DJI records; motor directions, encoder zero/travel, chassis IDs/gear ratios, and per-board BMI088 population need bench/hardware confirmation.
7. **Build evidence is incomplete.** `build/Debug-Gimbal` and `build/Debug-Chassis` contain no ELF; existing `build/verify-*` images were configured with a command-line `-DkWheelMaxSpeedDps=0.0F` macro, and no source definition exists. This model does not claim a successful current build.
8. **Documentation has drifted from code.** Older README text still mentions GM6020, a dedicated interboard RX handler, 50 ms UART7 output, and yaw UART7 output; the current code uses DM4310, shared CAN registration, 10 ms output, and a pitch provider. This model follows code.

## 7. Evidence strength

- **High confidence:** board roles and module switches, task names/priorities/periods, FDCAN mode tables, DM/DJI driver requirements, interboard protocol and task, RC/safety gating, UART/SPI/USB pin assignments.
- **Medium confidence:** physical wiring of the interboard bus, per-board BMI088 population, configured motor IDs and directions.
- **Low / unknown:** actual chassis hardware, measured travel/zero offsets, real-time jitter and bus load, referee-system and power-management integration.

## 8. Artifacts and viewing

| Artifact | Purpose |
|---|---|
| [`system-model.structurizr.dsl`](system-model.structurizr.dsl) | Canonical C4 model with context, container, and two component views. |
| [`system-context.structurizr.dsl`](system-context.structurizr.dsl) | Derived context-only projection for boundary discussions. |
| [`task-topology.dot`](task-topology.dot) | Task/ISR/shared-state map, including blocked and not-created paths. |
| [`can-topology.dot`](can-topology.dot) | Per-board FDCAN controllers, modes, motor IDs, and board-to-board bus. |
| [`system-model.evidence.md`](system-model.evidence.md) | Node/edge evidence, confidence, protocol mapping, and unknowns. |

Open `.structurizr.dsl` files with Qoder's Structurizr DSL viewer and `.dot` files with the Graphviz/DOT viewer. Neither Structurizr nor Graphviz CLI was available in this environment, so the sources were not tool-rendered here; the DSL and DOT remain the authoritative artifacts.
