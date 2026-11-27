/** @file FSi6xConfig.hpp @brief FSi6x 接收机的板级 UART 和 SBUS 通道映射。 */
#pragma once

#include <array>
#include <cstdint>

#include "FSi6x.hpp"
#include "rc.h"

extern "C"
{
#include "usart.h"
}

namespace rc::config
{
    inline constexpr auto kUartHandle = &huart5;
    inline constexpr std::uint32_t kOfflineTimeoutMs = 100U;
    //左右摇杆通道值定义
    inline constexpr std::array<std::uint8_t, CHANNEL_COUNT> kStickChannels{0U, 1U, 3U, 2U};
    // Assign two three-position transmitter switches to these channels before enabling robot output.
    inline constexpr std::uint8_t kSWASwitchChannel = 7U;
    inline constexpr std::uint8_t kSWBSwitchChannel = 8U;
    inline constexpr std::uint8_t kSWCSwitchChannel = 9U;
    inline constexpr std::uint8_t kSWDSwitchChannel = 10U;
    inline constexpr bool kSwitchHighMeansUp = false;
    inline constexpr bool kRightSwitchHighMeansUp = false;

    inline constexpr std::uint16_t kSwitchLowThreshold =
        (CHANNEL_MIN + CHANNEL_CENTER) / 2U;
    inline constexpr std::uint16_t kSwitchHighThreshold =
        (CHANNEL_CENTER + CHANNEL_MAX) / 2U;

} // namespace rc::config
