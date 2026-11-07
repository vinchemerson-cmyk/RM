workspace "RM Infantry H723 — System Context" "Boundary-focused view of the dual-board firmware and its external hardware." {

    // Derived context-only projection of docs/architecture/system-model.structurizr.dsl.
    // Canonical current-state model: system-model.structurizr.dsl. Keep this file in sync when the evidence changes.

    !identifiers hierarchical

    model {

        operator  = person "Robot Operator / 操作手" "Drives the DT7 remote and performs arm and e-stop gestures."
        developer = person "Firmware Developer / 开发者" "Flashes role images and reads RTT, UART7, and USB telemetry."

        infantry = softwareSystem "RM Infantry H723 Firmware / 步兵固件" "One source tree built as a gimbal-board or chassis-board image; STM32H723VGT6 + FreeRTOS."

        dt7 = softwareSystem "DT7 Remote + DR16 Receiver / 遥控链路" "18-byte DBUS frames on UART5." {
            tags "External"
        }
        gimbalMotors = softwareSystem "DM4310 Gimbal Motors / 云台电机" "Yaw and aim pitch on the gimbal board's FDCAN1 FD bus." {
            tags "External"
        }
        shootMotors = softwareSystem "M3508/M2006 Shoot Motors / 发射电机" "Two friction wheels and one feeder on FDCAN2 classic." {
            tags "External"
        }
        chassisMotors = softwareSystem "M3508/M2006 Chassis Motors / 底盘电机" "Four omni wheels on the chassis board's FDCAN1 classic bus; not registered." {
            tags "External"
        }
        bmi088 = softwareSystem "BMI088 IMU / 六轴传感器" "SPI2 DMA; one local sensor per board is assumed." {
            tags "External"
        }
        usbHost = softwareSystem "USB CDC Host / 上位机" "Receives Roll/Pitch/Yaw text." {
            tags "External"
        }
        uart7Host = softwareSystem "UART7 Telemetry Host / 遥测上位机" "Receives FireWater CSV at 921600 baud." {
            tags "External"
        }
        rttProbe = softwareSystem "SWD/RTT Debug Probe / 调试器" "CMSIS-DAP probe for flashing and RTT logs." {
            tags "External"
        }

        operator -> dt7 "Operates" "2.4 GHz radio"
        developer -> rttProbe "Flashes and reads logs" "RTT Viewer / OpenOCD"
        dt7 -> infantry "DBUS input" "UART5 100 kbit/s, 8E1"
        infantry -> gimbalMotors "MIT torque commands and feedback" "FDCAN1 FD"
        infantry -> shootMotors "DJI current commands and feedback" "FDCAN2 classic"
        infantry -> chassisMotors "Velocity-PI current commands and feedback; not registered" "FDCAN1 classic"
        infantry -> bmi088 "Local SPI2 sample stream" "SPI2 DMA"
        infantry -> usbHost "Attitude telemetry" "USB CDC"
        infantry -> uart7Host "Role-specific CSV telemetry; current gimbal pitch channels are zero" "UART7 921600"
        rttProbe -> infantry "SWD and RTT" "SWD 1 MHz"
    }

    views {
        systemContext infantry "SystemContext" "The firmware system, its operator, and directly connected hardware." {
            include *
            autoLayout lr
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
        }
    }
}
