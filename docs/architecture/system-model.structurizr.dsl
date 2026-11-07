workspace "RM Infantry H723 — Current State" "Dual-board STM32H723 firmware: system context, containers, and application components." {

    // RM Infantry H723 — current-state C4 model
    // Scope: working tree on branch 全向, 2026-10-31. Source of truth for the C4 views.
    // Evidence: docs/architecture/system-model.evidence.md
    // Reading guide: docs/architecture/system-model.summary.md

    !identifiers hierarchical

    model {

        operator  = person "Robot Operator / 操作手" "Drives the DT7 remote and performs the dual-DOWN arm and e-stop gestures."
        developer = person "Firmware Developer / 开发者" "Builds a gimbal or chassis role image and reads RTT, UART7, and USB CDC telemetry."

        infantry = softwareSystem "RM Infantry H723 Firmware / 步兵固件" "One source tree compiled into a gimbal-board or chassis-board role; STM32H723VGT6 + FreeRTOS + C/C++." {

            gimbalBoard = container "Gimbal Board Firmware / 云台板固件" "Role 1 image: RC, safety, two-axis DM gimbal, friction wheels and feeder, IMU, interboard link, UART7 and USB telemetry." "STM32H723VGT6, FreeRTOS, C++" {

                gAssembly = component "Robot Assembly / 整车装配" "InfantryInit() selects enabled modules at compile time, starts tasks, and chooses the UART7 provider by board role." "C++"
                gRc = component "RC Ingest / 遥控输入" "UART5 DMA+Idle ISR parses 18-byte DBUS frames and exposes a critical-section snapshot plus a 100 ms online timeout." "C++ / FreeRTOS"
                gSafety = component "Safety Interlock / 安全联锁" "Dual-DOWN e-stop, stick-neutral arm gesture, and the global ShouldOutput() actuator gate." "C++ / FreeRTOS"
                gGimbalCtl = component "Gimbal Control / 云台控制" "GimbalTask at 1 kHz: LQI position targets and DM MIT torque commands for yaw and aim pitch; folding pitch is disabled." "C++ / 1 kHz"
                gShootCtl = component "Shoot Control / 发射控制" "ShootTask at 1 kHz: friction-wheel and feeder state machine on top of DJI speed/current loops; feeder registration is currently blocked." "C++ / 1 kHz" {
                    tags "Blocked"
                }
                gInterboard = component "Interboard Link / 双板通信" "InterboardTask at 2 ms: shared-CAN FD bridge, 100 ms heartbeat, 300 ms offline detection, and message-center topics." "C++ / 2 ms"
                gMsgCenter = component "Message Center / 消息中心" "In-process latest-value publish/subscribe topics used by interboard and application consumers." "C"
                gUart7 = component "UART7 Telemetry / 串口遥测" "EncoderSerialTask at 10 ms formats eight pitch channels; the selected provider currently has no writer." "C++ / 10 ms" {
                    tags "Partial"
                }
                gUsb = component "USB CDC Telemetry / USB 遥测" "UsbSerialTask sends Roll/Pitch/Yaw text at about 100 Hz after USB enumeration." "C++ / 100 Hz"
                gImu = component "IMU Task / 姿态采样" "ImuTask samples BMI088 over SPI2 DMA at about 500 Hz and publishes a complementary-filter attitude." "C++ / 500 Hz"
                gDm = component "DM MIT Driver / 达妙驱动" "DM4310 MIT protocol: feedback decode, timeout handling, and 8-byte torque frames sent every second 1 ms cycle." "C++"
                gDji = component "DJI Motor Driver / DJI 驱动" "M3508/M2006 feedback decode, speed/current PI, and merged 0x200 command frames; duplicate feedback IDs are rejected." "C++"
                gCan = component "CAN BSP / FDCAN 封装" "CAN_<classicCan> and CAN_<Fdcan> registration, hardware filters, ISR routing, and shared TX FIFO access." "C++ templates"
                gUsart = component "USART BSP / 串口封装" "DMA+Idle receive, DMA transmit, and callback dispatch for UART5 and UART7." "C++"
            }

            chassisBoard = container "Chassis Board Firmware / 底盘板固件" "Role 0 image: safety, four-wheel chassis module, IMU, interboard link, UART7 and USB telemetry; chassis hardware is not yet assembled." "STM32H723VGT6, FreeRTOS, C++" {

                cAssembly = component "Robot Assembly / 整车装配" "InfantryInit() starts IMU, UART7, USB, interboard, and safety; chassis Init() failure is non-fatal." "C++"
                cSafety = component "Safety Interlock / 安全联锁" "SafetyTask runs without a local RC input; the arm state stays false and ShouldOutput() stays closed." "C++ / FreeRTOS"
                cChassisCtl = component "Chassis Control / 底盘控制" "Planned ChassisTask at 1 kHz: omni inverse kinematics and four-wheel speed PI; Init() currently fails configuration validation, so no task is created." "C++ / 1 kHz" {
                    tags "NotAssembled"
                }
                cInterboard = component "Interboard Link / 双板通信" "InterboardTask at 2 ms: heartbeat and topic bridge; chassis command RX registration is only reached after chassis Init() succeeds." "C++ / 2 ms" {
                    tags "Partial"
                }
                cMsgCenter = component "Message Center / 消息中心" "In-process latest-value publish/subscribe topics." "C"
                cUart7 = component "UART7 Telemetry / 串口遥测" "EncoderSerialTask at 10 ms formats twelve wheel channels; values stay zero while the chassis task is absent." "C++ / 10 ms" {
                    tags "Partial"
                }
                cUsb = component "USB CDC Telemetry / USB 遥测" "UsbSerialTask sends Roll/Pitch/Yaw text at about 100 Hz after USB enumeration." "C++ / 100 Hz"
                cImu = component "IMU Task / 姿态采样" "ImuTask samples BMI088 over SPI2 DMA and publishes attitude; physical IMU population is assumed per board." "C++ / 500 Hz"
                cDji = component "DJI Motor Driver / DJI 驱动" "Same DJI driver as the gimbal role; no wheel motor is registered in the current tree." "C++" {
                    tags "NotAssembled"
                }
                cCan = component "CAN BSP / FDCAN 封装" "CAN_<classicCan> and CAN_<Fdcan> registration, filters, ISR routing, and shared TX FIFO access." "C++ templates"
                cUsart = component "USART BSP / 串口封装" "DMA+Idle receive, DMA transmit, and callback dispatch for UART5 and UART7." "C++"
            }
        }

        dt7 = softwareSystem "DT7 Remote + DR16 Receiver / 遥控链路" "Operator radio link; DR16 outputs 18-byte DBUS frames on UART5." {
            tags "External"
        }
        gimbalMotors = softwareSystem "DM4310 Gimbal Motors / 云台电机" "Yaw and aim-pitch DM4310 drives on the gimbal board's FDCAN1 FD bus; folding pitch is not registered." {
            tags "External"
        }
        shootMotors = softwareSystem "M3508/M2006 Shoot Motors / 发射电机" "Two M3508 friction wheels and one M2006 feeder on FDCAN2 classic; feeder feedback ID conflicts with the left wheel." {
            tags "External"
        }
        chassisMotors = softwareSystem "M3508/M2006 Chassis Motors / 底盘电机" "Four omni wheels on the chassis board's FDCAN1 classic bus; IDs, gear ratios, and direction are not configured." {
            tags "External"
        }
        bmi088 = softwareSystem "BMI088 IMU / 六轴传感器" "Six-axis sensor on SPI2 with DMA; evidence assumes one local sensor per board, physical population is unverified." {
            tags "External"
        }
        usbHost = softwareSystem "USB CDC Host / 上位机" "Host that receives Roll/Pitch/Yaw text over USB OTG HS CDC." {
            tags "External"
        }
        uart7Host = softwareSystem "UART7 Telemetry Host / 遥测上位机" "Receives FireWater CSV at 921600 baud." {
            tags "External"
        }
        rttProbe = softwareSystem "SWD/RTT Debug Probe / 调试器" "OpenOCD-compatible CMSIS-DAP probe used for flashing and SEGGER RTT logs." {
            tags "External"
        }

        // Context and container relationships.
        operator -> dt7 "Operates" "2.4 GHz radio"
        developer -> rttProbe "Flashes and reads logs" "RTT Viewer / OpenOCD"
        dt7 -> infantry.gimbalBoard "DBUS input" "UART5 100 kbit/s, 8E1"
        infantry.gimbalBoard -> gimbalMotors "MIT torque commands and feedback" "FDCAN1 FD"
        infantry.gimbalBoard -> shootMotors "DJI current commands and feedback" "FDCAN2 classic 1 Mbit/s"
        infantry.chassisBoard -> chassisMotors "Velocity-PI current commands and feedback; no motors registered" "FDCAN1 classic 1 Mbit/s"
        infantry.gimbalBoard -> bmi088 "Local SPI2 sample stream" "SPI2 DMA"
        infantry.chassisBoard -> bmi088 "Local SPI2 sample stream; population assumed" "SPI2 DMA"
        infantry.gimbalBoard -> usbHost "Attitude telemetry" "USB CDC"
        infantry.chassisBoard -> usbHost "Attitude telemetry" "USB CDC"
        infantry.gimbalBoard -> uart7Host "Eight pitch channels; currently all zero because the pitch snapshot is not published" "UART7 921600"
        infantry.chassisBoard -> uart7Host "Twelve wheel channels; zero while the chassis task is absent" "UART7 921600"
        rttProbe -> infantry.gimbalBoard "SWD and RTT" "SWD 1 MHz"
        rttProbe -> infantry.chassisBoard "SWD and RTT" "SWD 1 MHz"
        infantry.gimbalBoard -> infantry.chassisBoard "Interboard frames: 0x301 heartbeat and topics" "CAN FD"
        infantry.chassisBoard -> infantry.gimbalBoard "Interboard frames: 0x302 heartbeat and topics" "CAN FD"

        // Context-level aggregates so the SystemContext view remains complete when containers are hidden.
        dt7 -> infantry "DBUS input (aggregate)" "UART5 100 kbit/s, 8E1"
        infantry -> gimbalMotors "Gimbal-board MIT commands and feedback (aggregate)" "FDCAN1 FD"
        infantry -> shootMotors "Gimbal-board DJI commands and feedback (aggregate)" "FDCAN2 classic"
        infantry -> chassisMotors "Chassis-board velocity commands and feedback (aggregate; not registered)" "FDCAN1 classic"
        infantry -> bmi088 "Local IMU sample streams (aggregate; per-board population assumed)" "SPI2 DMA"
        infantry -> usbHost "Attitude telemetry (aggregate)" "USB CDC"
        infantry -> uart7Host "Role-specific CSV telemetry (aggregate)" "UART7 921600"
        rttProbe -> infantry "SWD and RTT (aggregate)" "SWD 1 MHz"

        // Gimbal-board component relationships.
        infantry.gimbalBoard.gAssembly -> infantry.gimbalBoard.gRc "Starts UART5 ingest and task"
        infantry.gimbalBoard.gAssembly -> infantry.gimbalBoard.gSafety "Starts safety task"
        infantry.gimbalBoard.gAssembly -> infantry.gimbalBoard.gGimbalCtl "Starts gimbal task"
        infantry.gimbalBoard.gAssembly -> infantry.gimbalBoard.gShootCtl "Starts shoot task"
        infantry.gimbalBoard.gAssembly -> infantry.gimbalBoard.gInterboard "Starts interboard bridge"
        infantry.gimbalBoard.gAssembly -> infantry.gimbalBoard.gUart7 "Starts UART7 provider"
        infantry.gimbalBoard.gAssembly -> infantry.gimbalBoard.gUsb "Starts USB telemetry"
        infantry.gimbalBoard.gAssembly -> infantry.gimbalBoard.gImu "Starts IMU task"
        infantry.gimbalBoard.gRc -> infantry.gimbalBoard.gSafety "Online state and switch snapshot"
        infantry.gimbalBoard.gRc -> infantry.gimbalBoard.gGimbalCtl "Right-stick snapshot"
        infantry.gimbalBoard.gRc -> infantry.gimbalBoard.gShootCtl "Switch snapshot"
        infantry.gimbalBoard.gSafety -> infantry.gimbalBoard.gGimbalCtl "ShouldOutput() gate"
        infantry.gimbalBoard.gSafety -> infantry.gimbalBoard.gShootCtl "ShouldOutput() gate"
        infantry.gimbalBoard.gGimbalCtl -> infantry.gimbalBoard.gDm "Torque setpoints"
        infantry.gimbalBoard.gDm -> infantry.gimbalBoard.gCan "MIT frames and feedback"
        infantry.gimbalBoard.gShootCtl -> infantry.gimbalBoard.gDji "Speed and angle setpoints"
        infantry.gimbalBoard.gDji -> infantry.gimbalBoard.gCan "0x200 frames and feedback"
        infantry.gimbalBoard.gInterboard -> infantry.gimbalBoard.gCan "Link frames"
        infantry.gimbalBoard.gInterboard -> infantry.gimbalBoard.gMsgCenter "Topic publish and subscribe"
        infantry.gimbalBoard.gUart7 -> infantry.gimbalBoard.gGimbalCtl "GetPitchControlSnapshot provider; no publisher"
        infantry.gimbalBoard.gUart7 -> infantry.gimbalBoard.gUsart "UART7 DMA transmit"
        infantry.gimbalBoard.gRc -> infantry.gimbalBoard.gUsart "UART5 receive callback"
        infantry.gimbalBoard.gUsb -> infantry.gimbalBoard.gImu "Latest attitude sample"

        // Chassis-board component relationships.
        infantry.chassisBoard.cAssembly -> infantry.chassisBoard.cSafety "Starts safety task"
        infantry.chassisBoard.cAssembly -> infantry.chassisBoard.cChassisCtl "Init() returns false; no task created"
        infantry.chassisBoard.cAssembly -> infantry.chassisBoard.cInterboard "Starts interboard bridge"
        infantry.chassisBoard.cAssembly -> infantry.chassisBoard.cUart7 "Starts UART7 provider"
        infantry.chassisBoard.cAssembly -> infantry.chassisBoard.cUsb "Starts USB telemetry"
        infantry.chassisBoard.cAssembly -> infantry.chassisBoard.cImu "Starts IMU task"
        infantry.chassisBoard.cSafety -> infantry.chassisBoard.cChassisCtl "ShouldOutput() gate; no local RC means false"
        infantry.chassisBoard.cChassisCtl -> infantry.chassisBoard.cDji "Wheel speed setpoints"
        infantry.chassisBoard.cDji -> infantry.chassisBoard.cCan "0x200 frames and feedback; no wheels registered"
        infantry.chassisBoard.cInterboard -> infantry.chassisBoard.cCan "Link frames"
        infantry.chassisBoard.cInterboard -> infantry.chassisBoard.cMsgCenter "Topic publish and subscribe"
        infantry.chassisBoard.cUart7 -> infantry.chassisBoard.cChassisCtl "GetTelemetrySnapshot provider; zeros while absent"
        infantry.chassisBoard.cUart7 -> infantry.chassisBoard.cUsart "UART7 DMA transmit"
        infantry.chassisBoard.cUsb -> infantry.chassisBoard.cImu "Latest attitude sample"
    }

    views {

        systemContext infantry "SystemContext" "The firmware system, its operator, and the external hardware it touches." {
            include *
            autoLayout lr
        }

        container infantry "Containers" "The two role-specific firmware images and their physical links." {
            include *
            autoLayout lr
        }

        component infantry.gimbalBoard "GimbalComponents" "Application and driver components inside the gimbal-board image." {
            include *
            autoLayout tb
        }

        component infantry.chassisBoard "ChassisComponents" "Application and driver components inside the chassis-board image." {
            include *
            autoLayout tb
        }

        styles {
            element "Person" {
                shape person
                background #08427b
                color #ffffff
            }
            element "External" {
                background #8c8c8c
                color #ffffff
            }
            element "Assumed" {
                background #b0b0b0
                color #1f1f1f
            }
            element "Blocked" {
                background #f5c6cb
                color #611a15
            }
            element "NotAssembled" {
                background #d9d9d9
                color #333333
            }
            element "Partial" {
                background #ffe8a1
                color #4d3b00
            }
        }
    }
}
