/** @file rc.cpp @brief UART DMA+Idle 接收 SBUS 并发布应用层遥控快照。 */
#include "rc.h"

#include <algorithm>

#include "FSi6x.hpp"
#include "FSi6xConfig.hpp"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "main.h"
#include "task.h"
#include "usart/usart.hpp"
#include "usart/usartConfig.hpp"

namespace
{
    usart* uartInstance{};
    rc::RC_Data_s latest{};
    rc::sbus::StreamParser parser{};
    std::uint32_t lastReceiveTick{};

    bool IsMappedChannelsValid(const rc::sbus::Frame& frame)
    {
        const auto valid = [&frame](std::uint8_t channel)
        {
            const std::uint16_t raw = frame.channels[channel];
            return raw >= rc::CHANNEL_MIN && raw <= rc::CHANNEL_MAX;
        };

        for (const std::uint8_t channel : rc::config::kStickChannels)
            if (!valid(channel))
                return false;
        return valid(rc::config::kSWASwitchChannel) && valid(rc::config::kSWBSwitchChannel) &&
               valid(rc::config::kSWCSwitchChannel) && valid(rc::config::kSWDSwitchChannel);
    }

    rc::CH_SW_Status_c DecodeSwitch(std::uint16_t raw, bool highMeansUp)
    {
        if (raw < rc::config::kSwitchLowThreshold)
            return highMeansUp ? rc::CH_SW_Status_c::DOWN : rc::CH_SW_Status_c::UP;
        if (raw > rc::config::kSwitchHighThreshold)
            return highMeansUp ? rc::CH_SW_Status_c::UP : rc::CH_SW_Status_c::DOWN;

        return rc::CH_SW_Status_c::MIDDLE;
    }

    /** @brief USART 接收回调运行于中断上下文；只解码并短暂发布一份快照。 */
    void OnReceive(usart* instance)
    {
        if (instance == nullptr)
            return;

        const auto& rx = instance->Receive();
        const std::size_t size = std::min<std::size_t>(rx.rx_size, rx.rx_buffer.size());
        const std::uint32_t now = osKernelGetTickCount();
        if (now - lastReceiveTick > rc::config::kOfflineTimeoutMs)
            parser.Reset();
        lastReceiveTick = now;

        rc::sbus::Frame frame{};
        if (parser.Push(rx.rx_buffer.data(), size, frame) == 0U || !IsMappedChannelsValid(frame))
            return;

        rc::RC_Data_s decoded{};
        for (std::size_t i = 0U; i < rc::config::kStickChannels.size(); ++i)
            decoded.channels[i] = frame.channels[rc::config::kStickChannels[i]];

        decoded.CH7_SWA_e = DecodeSwitch(frame.channels[rc::config::kSWASwitchChannel], rc::config::kSwitchHighMeansUp);
        decoded.CH8_SWB_e = DecodeSwitch(frame.channels[rc::config::kSWBSwitchChannel], rc::config::kSwitchHighMeansUp);
        decoded.CH9_SWC_e = DecodeSwitch(frame.channels[rc::config::kSWCSwitchChannel], rc::config::kSwitchHighMeansUp);
        decoded.CH10_SWD_e = DecodeSwitch(frame.channels[rc::config::kSWDSwitchChannel], rc::config::kRightSwitchHighMeansUp);

        decoded.received = true;
        decoded.last_update_tick = now;

        const UBaseType_t interruptMask = taskENTER_CRITICAL_FROM_ISR();
        latest = decoded;
        taskEXIT_CRITICAL_FROM_ISR(interruptMask);
    }
} // namespace

rc::RC_Data_s rc::Snapshot()
{
    taskENTER_CRITICAL();
    const RC_Data_s snapshot = latest;
    taskEXIT_CRITICAL();
    return snapshot;
}

float rc::Normalize(std::uint16_t raw)
{
    const std::int32_t delta = static_cast<std::int32_t>(raw) - CHANNEL_CENTER;
    if (delta >= -static_cast<std::int32_t>(CHANNEL_DEADBAND) &&
        delta <= static_cast<std::int32_t>(CHANNEL_DEADBAND))
        return 0.0F;
    if (raw <= CHANNEL_MIN)
        return -1.0F;
    if (raw >= CHANNEL_MAX)
        return 1.0F;

    const float range = static_cast<float>(delta < 0
        ? CHANNEL_CENTER - CHANNEL_MIN
        : CHANNEL_MAX - CHANNEL_CENTER);
    return static_cast<float>(delta) / range;
}

bool rc::AboveLowPosition(std::uint16_t raw)
{
    return raw > config::kSwitchLowThreshold;
}

float rc::RightHorizontal() { return Normalize(Snapshot().channels[0]); }//-1~+1
float rc::RightVertical() { return Normalize(Snapshot().channels[1]); }
float rc::LeftHorizontal() { return Normalize(Snapshot().channels[2]); }
float rc::LeftVertical() { return Normalize(Snapshot().channels[3]); }

float rc::LeftRoller(){return Normalize(Snapshot().channels[4])+1;}//0~1
float rc::RightRoller(){return Normalize(Snapshot().channels[5])+1;}


bool rc::IsOnline()
{
    const RC_Data_s state = Snapshot();
    return state.received &&
           osKernelGetTickCount() - state.last_update_tick <= config::kOfflineTimeoutMs;
}

void rc::Init()
{
    if (uartInstance != nullptr)
        return;

    const usartConfig::Config config{
        .usart_handle = config::kUartHandle,
        .tx_mode = usartConfig::NO_TRANSFER,
        .rx_data_len = usartConfig::RX_BUF_SIZE,
        .usart_callback_func = OnReceive,
        .module_instance = &uartInstance,
    };
    uartInstance = usart::Register(config);
    if (uartInstance == nullptr)
        Error_Handler();
}
