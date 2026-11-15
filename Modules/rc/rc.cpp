/** @file rc.cpp @brief UART DMA+Idle 接收 SBUS 并发布应用层遥控快照。 */
#include "rc.h"

#include <algorithm>

#include "FSi6x.hpp"
#include "FSi6xConfig.hpp"
#include "FreeRTOS.h"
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
        return valid(rc::config::kLeftSwitchChannel) && valid(rc::config::kRightSwitchChannel);
    }

    std::uint8_t DecodeSwitch(std::uint16_t raw, bool highMeansUp)
    {
        if (raw < rc::config::kSwitchLowThreshold)
            return static_cast<std::uint8_t>(highMeansUp ? rc::Left_Switch_e::DOWN : rc::Left_Switch_e::UP);
        if (raw > rc::config::kSwitchHighThreshold)
            return static_cast<std::uint8_t>(highMeansUp ? rc::Left_Switch_e::UP : rc::Left_Switch_e::DOWN);
        return static_cast<std::uint8_t>(rc::Left_Switch_e::MIDDLE);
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
        for (std::size_t i = 0U; i < rc::CHANNEL_COUNT; ++i)
            decoded.channels[i] = frame.channels[rc::config::kStickChannels[i]];
        decoded.switch_left = static_cast<rc::Left_Switch_e>(
            DecodeSwitch(frame.channels[rc::config::kLeftSwitchChannel],
                         rc::config::kLeftSwitchHighMeansUp));
        decoded.switch_right = static_cast<rc::Right_Switch_e>(
            DecodeSwitch(frame.channels[rc::config::kRightSwitchChannel],
                         rc::config::kRightSwitchHighMeansUp));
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

float rc::RightHorizontal() { return Normalize(Snapshot().channels[0]); }
float rc::RightVertical() { return Normalize(Snapshot().channels[1]); }
float rc::LeftHorizontal() { return Normalize(Snapshot().channels[2]); }
float rc::LeftVertical() { return Normalize(Snapshot().channels[3]); }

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
        .usart_handle = rc::config::kUartHandle,
        .tx_mode = usartConfig::NO_TRANSFER,
        .rx_data_len = usartConfig::RX_BUF_SIZE,
        .usart_callback_func = OnReceive,
        .module_instance = &uartInstance,
    };
    uartInstance = usart::Register(config);
    if (uartInstance == nullptr)
        Error_Handler();
}
