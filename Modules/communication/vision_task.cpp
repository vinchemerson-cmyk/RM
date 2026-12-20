/**
 * @file vision_task.cpp
 * @brief 视觉上位机 USB CDC 通信：接收解析 + 400/100 Hz 上行。
 *
 * 接收在 USB 中断中完成解析，任务侧通过 RecvSnapshot() 关中断拷贝。
 * 上行 0x60 优先使用 EXAMEN 姿态，失效时沿用编码器相对角回退，
 * 0x61 默认蓝方/常规自瞄/不追踪，可由应用通过 SetNonRealtimeData() 更新。
 */

#include "communication/vision_task.h"

#include <cmath>
#include <cstddef>

#include "cmsis_os2.h"
#include "gimbal/gimbal.h"
#include "imu/ExamenPitch.h"
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"

extern "C" USBD_HandleTypeDef hUsbDeviceHS;

namespace
{
    constexpr uint32_t kOnlineTimeoutTicks  = 50U;  // 50 ms 无合法 0x10 帧判定离线
    constexpr uint32_t kEnemyTimeoutTicks   = 300U; // 10 Hz 0x11 允许连续丢 2 帧
    constexpr uint32_t kTxStallTimeoutTicks = 50U;  // USB IN 端点滞留超过 50 ms 自动冲刷恢复
    constexpr float    kDegToRad            = 0.017453292519943295F;
    constexpr float    kRadToDeg            = 57.29577951308232F;

    osThreadId_t taskHandle = nullptr;

    constexpr osThreadAttr_t taskAttrs = {
        .name       = "VisionTask",
        .stack_size = 2048U,
        .priority   = osPriorityNormal,
    };

    Vision_Recv_s          recvData{}; // USB 中断写
    // 默认上行状态：蓝方 + 常规自瞄 + 开启追踪 + 23.0 m/s 标称弹速（避免未接裁判系统时弹速为 0）。
    Tx_NonReal_Time_Data_s nonRealtimeData{
        .aimbot_mode        = AIM_NORMAL,
        .self_team_color    = COLOR_BLUE,
        .is_track           = 1U,
        .shoot_heat_rate    = 0U,
        .referee_bull_speed = 23.0F,
    };
    uint32_t               lastValidTick       = 0U;
    uint32_t               lastGimbalTick      = 0U;
    uint32_t               lastEnemyTick       = 0U;
    uint32_t               rxGimbalFrames      = 0U;
    uint32_t               rxEnemyFrames       = 0U;
    uint32_t               rxParseFails        = 0U;
    uint32_t               txRealtimeFrames    = 0U;
    uint32_t               txNonRealtimeFrames = 0U;
    uint32_t               txStallResets       = 0U;
    uint32_t               txBusySinceTick     = 0U;
    uint32_t               lastLineStateSeq    = 0U;
    bool                   txBusyTracked       = false;
    bool                   everValid           = false;
    bool                   everGimbalValid     = false;
    bool                   everEnemyValid      = false;
    vision::WorldMotion    worldMotion{};
    uint32_t               motionTick{};
    uint8_t                txBuffer[VISION_REALTIME_FRAME_LEN]{};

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

    /** @brief USB CDC 接收回调（中断上下文）：逐帧校验并分别刷新 0x10 / 0x11 时效与计数。 */
    void OnUsbReceive(uint8_t* buf, uint32_t len)
    {
        if (buf == nullptr || len == 0U || len > 0xFFFFU)
        {
            return;
        }
        const uint16_t totalLen = static_cast<uint16_t>(len);
        uint16_t offset = 0U;
        while (offset + 3U <= totalLen)
        {
            if (buf[offset] != VISION_SOF)
            {
                ++rxParseFails;
                ++offset;
                continue;
            }
            const uint8_t type = buf[offset + 1U];
            const uint16_t frameLen = (type == RECEIVE_GIMBAL_CONTROL)
                                          ? VISION_GIMBAL_FRAME_LEN
                                          : ((type == RECEIVE_ENEMY_DATA) ? VISION_ENEMY_FRAME_LEN : 0U);
            if (frameLen == 0U || offset + frameLen > totalLen)
            {
                ++rxParseFails;
                break;
            }
            Vision_Recv_s parsed{};
            if (vision_parse(buf + offset, &parsed, frameLen) > 0U)
            {
                const uint32_t now = osKernelGetTickCount();
                if (type == RECEIVE_GIMBAL_CONTROL)
                {
                    recvData.cmd_data_type = RECEIVE_GIMBAL_CONTROL;
                    recvData.gimbal_data   = parsed.gimbal_data;
                    lastGimbalTick         = now;
                    everGimbalValid        = true;
                    ++rxGimbalFrames;
                }
                else
                {
                    recvData.cmd_data_type     = RECEIVE_ENEMY_DATA;
                    recvData.fire_control_data = parsed.fire_control_data;
                    lastEnemyTick              = now;
                    everEnemyValid             = true;
                    ++rxEnemyFrames;
                }
                lastValidTick = now;
                everValid     = true;
                offset        = static_cast<uint16_t>(offset + frameLen);
            }
            else
            {
                ++rxParseFails;
                ++offset;
            }
        }
    }

    void SendRealtime()
    {
        if (!TxIdle())
        {
            return;
        }

        Tx_Real_Time_Data_s realtime{};
        imu::examen::EulerSample attitude{};
        if (imu::examen::LatestEuler(attitude))
        {
            realtime.yaw   = attitude.yaw_deg * kDegToRad;
            realtime.pitch = attitude.pitch_deg * kDegToRad;
        }
        else
        {
            const auto snapshot = gimbal::GetEncoderSnapshot();
            realtime.yaw   = snapshot.yaw.position_actual_deg * kDegToRad;
            realtime.pitch = snapshot.aim_pitch.position_actual_deg * kDegToRad;
        }
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        const auto motion = worldMotion;
        const auto tick = motionTick;
        __set_PRIMASK(primask);
        if (osKernelGetTickCount() - tick < kOnlineTimeoutTicks)
        {
            realtime.Velocity_X = motion.vx_mps;
            realtime.Velocity_Y = motion.vy_mps;
            realtime.Acceleration_X = motion.ax_mps2;
            realtime.Acceleration_Y = motion.ay_mps2;
        }

        Vision_Send_s message{};
        message.cmd_data_type   = TX_REAL_TIME_DATA;
        message.real_time_data  = realtime;

        const uint16_t frameLen = vision_build(&message, txBuffer, sizeof(txBuffer));
        if (frameLen > 0U && CDC_Transmit_HS(txBuffer, frameLen) == USBD_OK)
        {
            txBusyTracked   = true;
            txBusySinceTick = osKernelGetTickCount();
            ++txRealtimeFrames;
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
        if (frameLen > 0U && CDC_Transmit_HS(txBuffer, frameLen) == USBD_OK)
        {
            txBusyTracked   = true;
            txBusySinceTick = osKernelGetTickCount();
            ++txNonRealtimeFrames;
        }
    }

    /** @brief 监控 USB CDC 发送通道：端口重连或 IN 端点滞留超时时主动冲刷，防止 TxState 永久卡死。 */
    bool MaintainUsbTx(uint32_t now)
    {
        const uint32_t lineSeq = CDC_GetLineStateSeq();
        if (lineSeq != lastLineStateSeq)
        {
            lastLineStateSeq = lineSeq;
            if (!TxIdle())
            {
                CDC_ResetTx_HS();
                ++txStallResets;
            }
            txBusyTracked = false;
            return true;
        }

        if (!TxIdle())
        {
            if (!txBusyTracked)
            {
                txBusyTracked   = true;
                txBusySinceTick = now;
            }
            else if (now - txBusySinceTick >= kTxStallTimeoutTicks)
            {
                CDC_ResetTx_HS();
                ++txStallResets;
                txBusyTracked = false;
            }
        }
        else
        {
            txBusyTracked = false;
        }
        return false;
    }

    void Task(void* argument)
    {
        (void)argument;
        uint32_t count = 0U;
        for (;;)
        {
            if (UsbReady())
            {
                const uint32_t now             = osKernelGetTickCount();
                const bool     hostReconnected = MaintainUsbTx(now);
                // 1 kHz 任务：0x60 每 10 周期发 4 帧（400 Hz），0x61 每 10 周期 1 帧（100 Hz）。
                const uint32_t phase = count % 10U;
                if (hostReconnected || phase == 0U || phase == 2U || phase == 5U || phase == 7U)
                {
                    SendRealtime();
                }
                else if (phase == 4U)
                {
                    SendNonRealtime();
                }
            }
            else
            {
                txBusyTracked = false;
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

vision::AimState vision::LatestAimState()
{
    AimState state{};
    Vision_Recv_s snap{};
    uint32_t gTick = 0U, eTick = 0U, gSeq = 0U;
    bool gEver = false, eEver = false;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    snap  = recvData;
    gTick = lastGimbalTick;
    eTick = lastEnemyTick;
    gSeq  = rxGimbalFrames;
    gEver = everGimbalValid;
    eEver = everEnemyValid;
    __set_PRIMASK(primask);

    const uint32_t now = osKernelGetTickCount();
    const bool gimbalFresh = gEver && (now - gTick) < kOnlineTimeoutTicks;
    const bool enemyFresh  = eEver && (now - eTick) < kEnemyTimeoutTicks;
    const bool valuesFinite = std::isfinite(snap.gimbal_data.yaw) &&
                              std::isfinite(snap.gimbal_data.pitch) &&
                              std::isfinite(snap.gimbal_data.yaw_speed) &&
                              std::isfinite(snap.gimbal_data.pitch_speed) &&
                              std::fabs(snap.gimbal_data.yaw) <= 360.0F &&
                              std::fabs(snap.gimbal_data.pitch) <= 85.0F;

    state.gimbal_fresh     = gimbalFresh && valuesFinite;
    state.enemy_fresh      = enemyFresh;
    state.find_target      = enemyFresh && (snap.fire_control_data.find_target != 0U);
    state.distance_m       = enemyFresh ? snap.fire_control_data.distance : 0U;
    state.track_active     = state.gimbal_fresh && (!enemyFresh || state.find_target);
    state.gimbal_seq       = gSeq;
    state.gimbal_tick      = gTick;
    if (state.gimbal_fresh)
    {
        state.yaw_deg          = snap.gimbal_data.yaw;
        state.pitch_deg        = snap.gimbal_data.pitch;
        state.yaw_speed_dps    = snap.gimbal_data.yaw_speed * kRadToDeg;
        state.pitch_speed_dps  = snap.gimbal_data.pitch_speed * kRadToDeg;
        state.fire_flag        = snap.gimbal_data.fire_flag != 0U;
        state.loader_frequency = snap.gimbal_data.loader_frequency;
    }
    return state;
}

void vision::SetNonRealtimeData(const Tx_NonReal_Time_Data_s& data)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    nonRealtimeData = data;
    __set_PRIMASK(primask);
}

void vision::SetWorldMotion(const WorldMotion& motion)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    worldMotion = motion;
    motionTick = osKernelGetTickCount();
    __set_PRIMASK(primask);
}
