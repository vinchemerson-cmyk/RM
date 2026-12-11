/**
 * @file Robot.cpp
 * @brief 在调度器启动前装配整车已实现的模块。
 */

#include "Robot.h"
#include "RobotConfig.hpp"
#include "FreeRTOS.h"
#include "BUZZER/BUZZER.h"
#include "chassis/chassis.h"

static_assert(configTICK_RATE_HZ == 1000U, "Remote and motor timing requires 1ms RTOS ticks");

namespace
{
    // 默认任务和应用任务的动态栈，TCB、内核任务和队列还会占用堆。
    constexpr size_t kApplicationStackBytes = 4096U +
                                              (InfantryInitialization::ENABLE_USB_SERIAL ? 2048U : 0U) +
                                              (InfantryInitialization::ENABLE_VISION_COMM ? 2048U : 0U) +
                                              (InfantryInitialization::ENABLE_EXAMEN_IMU ? 1536U : 0U) +
                                              (InfantryInitialization::ENABLE_SAFETY ? 1024U : 0U) +
                                              (InfantryInitialization::ENABLE_GIMBAL ? 2048U : 0U) +
                                              (InfantryInitialization::ENABLE_SHOOT ? 3072U : 0U) +
                                              (InfantryInitialization::ENABLE_INTERBOARD ? 2048U : 0U) +
                                              (InfantryInitialization::ENABLE_ENCODER_UART7 ? 2048U : 0U) +
                                              (InfantryInitialization::ENABLE_BUZZER ? 1024U : 0U) +
                                              (InfantryInitialization::ENABLE_CHASSIS ? 2048U : 0U);
    static_assert(configTOTAL_HEAP_SIZE > kApplicationStackBytes,
                  "FreeRTOS heap must fit the configured task stacks and kernel objects");
}

#include "main.h"
#include "BUZZER/buzzer_task.h"
#include "communication/interboard.h"
#include "communication/encoder_serial_task.h"
#include "communication/usb_serial_task.h"
#include "communication/vision_task.h"
#include "gimbal/gimbal.h"
#include "imu/ExamenPitch.h"
#include "log/bsp_log.h"
#include "rc/rc.h"
#include "safety/safety.h"
#include "shoot/shoot.h"

/** @brief 创建已启用的任务并注册通信接口；重复调用只装配一次。 */
void InfantryInit()
{
    static bool initialized = false;
    if (initialized)
    {
        return;
    }

    BSPLogInit();

    if constexpr (InfantryInitialization::ENABLE_USB_SERIAL)
    {
        serialTasks::CreateUsbSerialTask();
    }

    // 双板链路与同路设备统一注册；各模块都须在调度器启动前完成装配，不独占或重启总线。
    if constexpr (InfantryInitialization::ENABLE_INTERBOARD)
    {
        if (!interboard::Start())
        {
            Error_Handler();
        }
    }

    if constexpr (InfantryInitialization::ENABLE_BUZZER)
    {
        appTasks::CreateBuzzerTask();
    }

    if constexpr (InfantryInitialization::ENABLE_RC)
    {
        rc::Init();
    }

    if constexpr (InfantryInitialization::ENABLE_SAFETY)
    {
        safety::Init();
    }

    if constexpr (InfantryInitialization::kBoardRole == InfantryInitialization::BoardRole::Gimbal)
    {
        // CtrBoard-H7 PC15 enables the external 5 V rail used by the USART1 connector.
        GPIO_InitTypeDef powerEnable{};
        powerEnable.Pin = GPIO_PIN_15;
        powerEnable.Mode = GPIO_MODE_OUTPUT_PP;
        powerEnable.Pull = GPIO_NOPULL;
        powerEnable.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);
        HAL_GPIO_Init(GPIOC, &powerEnable);
    }

    if constexpr (InfantryInitialization::ENABLE_EXAMEN_IMU)
        imu::examen::CreateTask(InfantryInitialization::kBoardRole == InfantryInitialization::BoardRole::Chassis);

    // 云台任务运行时每周期查询遥控和急停状态。
    if constexpr (InfantryInitialization::ENABLE_GIMBAL)
    {
        gimbal::Init();
    }

    // 视觉上位机 USB CDC 协议；放在云台初始化之后，上行可直接读取云台快照。
    if constexpr (InfantryInitialization::ENABLE_VISION_COMM)
    {
        vision::Init();
    }

    if constexpr (InfantryInitialization::ENABLE_CHASSIS)
    {
        // 底盘硬件未确认时 Init() 返回 false；底盘板仍须启动 IMU/UART7/USB，不能整板停机。
        if (!chassis::Init())
        {
            LOGERROR("[robot] chassis not assembled; hardware/configuration incomplete");
        }
    }

    if constexpr (InfantryInitialization::ENABLE_SHOOT)
    {
        shoot::Init();
    }

    if constexpr (InfantryInitialization::ENABLE_ENCODER_UART7)
    {
        if constexpr (InfantryInitialization::kBoardRole == InfantryInitialization::BoardRole::Gimbal)
        {
            if constexpr (InfantryInitialization::ENABLE_EXAMEN_IMU)
                serialTasks::CreateImuSerialTask(false);
            else
                serialTasks::CreateAxisSerialTask(gimbal::GetYawControlSnapshot);
        }
        else
        {
            if constexpr (InfantryInitialization::ENABLE_EXAMEN_IMU)
                serialTasks::CreateImuSerialTask(true);
            else
                serialTasks::CreateChassisSerialTask(chassis::GetTelemetrySnapshot);
        }
    }


    initialized = true;
}
