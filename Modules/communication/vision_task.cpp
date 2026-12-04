/**
 * @file vision_task.cpp
 * @brief 视觉上位机 USB CDC 通信：接收解析 + 400/100 Hz 上行。
 *
 * 接收在 USB 中断中完成解析，任务侧通过 RecvSnapshot() 关中断拷贝。
 * 上行 0x60 使用云台编码器角（当前未启用 IMU，属于相对角回退），
 * 0x61 默认蓝方/常规自瞄/不追踪，可由应用通过 SetNonRealtimeData() 更新。
 */

#include "communication/vision_task.h"

#include <cstddef>

#include "cmsis_os2.h"
#include "gimbal/gimbal.h"
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"

extern "C" USBD_HandleTypeDef hUsbDeviceHS;

namespace
{
    constexpr uint32_t kOnlineTimeoutTicks = 50U; // 50 ms 无合法帧判定离线
    constexpr float    kDegToRad           = 0.017453292519943295F;

    osThreadId_t taskHandle = nullptr;

    constexpr osThreadAttr_t taskAttrs = {
        .name       = "VisionTask",
        .stack_size = 2048U,
        .priority   = osPriorityNormal,
    };

    Vision_Recv_s         recvData{};       // USB 中断写
    Tx_NonReal_Time_Data_s nonRealtimeData{};
    uint32_t              lastValidTick = 0U;
    bool                  everValid     = false;
    uint8_t               txBuffer[VISION_REALTIME_FRAME_LEN]{};

    bool UsbReady()
    {
        return hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED &&
               hUsbDeviceHS.pClassData != nullptr;
    }

    bool TxIdle()
    {
        auto* cdc = static_cast<USBD_CDC_HandleTypeDef*>(hUsbDeviceHS.pClassData);
        return cdc != nullptr && cdc->TxState == 0U;
    }

    /** @brief USB CDC 接收回调（中断上下文）。 */
    void OnUsbReceive(uint8_t* buf, uint32_t len)
    {
        if (buf == nullptr || len == 0U || len > 0xFFFFU)
        {
            return;
        }
        if (vision_parse(buf, &recvData, static_cast<uint16_t>(len)) > 0U)
        {
            lastValidTick = osKernelGetTickCount();
            everValid     = true;
        }
    }

    void SendRealtime()
    {
        if (!TxIdle())
        {
            return;
        }

        const auto          snapshot = gimbal::GetEncoderSnapshot();
        Tx_Real_Time_Data_s realtime{};
        realtime.yaw        = snapshot.yaw.position_actual_deg * kDegToRad;
        realtime.pitch      = snapshot.aim_pitch.position_actual_deg * kDegToRad;
        realtime.Velocity_X = 0.0F;
        realtime.Velocity_Y = 0.0F;

        Vision_Send_s message{};
        message.cmd_data_type   = TX_REAL_TIME_DATA;
        message.real_time_data  = realtime;

        const uint16_t frameLen = vision_build(&message, txBuffer, sizeof(txBuffer));
        if (frameLen > 0U)
        {
            (void)CDC_Transmit_HS(txBuffer, frameLen);
        }
    }

    void SendNonRealtime()
    {
        if (!TxIdle())
        {
            return;
        }

        Tx_NonReal_Time_Data_s nonRealtime{};
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        nonRealtime = nonRealtimeData;
        __set_PRIMASK(primask);

        Vision_Send_s message{};
        message.cmd_data_type         = TX_NONREAL_TIME_DATA;
        message.non_real_time_data    = nonRealtime;

        const uint16_t frameLen = vision_build(&message, txBuffer, sizeof(txBuffer));
        if (frameLen > 0U)
        {
            (void)CDC_Transmit_HS(txBuffer, frameLen);
        }
    }

    void Task(void* argument)
    {
        (void)argument;
        uint32_t count = 0U;
        for (;;)
        {
            if (UsbReady())
            {
                // 1 kHz 任务：0x60 每 10 周期发 4 帧（400 Hz），0x61 每 10 周期 1 帧（100 Hz）。
                const uint32_t phase = count % 10U;
                if (phase == 0U || phase == 2U || phase == 5U || phase == 7U)
                {
                    SendRealtime();
                }
                else if (phase == 4U)
                {
                    SendNonRealtime();
                }
            }
            ++count;
            osDelay(1U);
        }
    }
} // namespace

void vision::Init()
{
    if (taskHandle != nullptr)
    {
        return;
    }

    CDC_SetRxCallback(OnUsbReceive);

    taskHandle = osThreadNew(Task, nullptr, &taskAttrs);
    if (taskHandle == nullptr)
    {
        Error_Handler();
    }
}

bool vision::Online()
{
    return everValid && (osKernelGetTickCount() - lastValidTick) < kOnlineTimeoutTicks;
}

Vision_Recv_s vision::RecvSnapshot()
{
    Vision_Recv_s snapshot{};
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    snapshot = recvData;
    __set_PRIMASK(primask);
    return snapshot;
}

void vision::SetNonRealtimeData(const Tx_NonReal_Time_Data_s& data)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    nonRealtimeData = data;
    __set_PRIMASK(primask);
}
