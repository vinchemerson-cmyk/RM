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

    // SBUS indexes are zero-based. Restore the public API order: right X/Y, left X/Y.
    inline constexpr std::array<std::uint8_t, CHANNEL_COUNT> kStickChannels{0U, 1U, 3U, 2U};
    // Assign two three-position transmitter switches to these channels before enabling robot output.
    inline constexpr std::uint8_t kLeftSwitchChannel = 8U;
    inline constexpr std::uint8_t kRightSwitchChannel = 9U;
    inline constexpr bool kLeftSwitchHighMeansUp = true;
    inline constexpr bool kRightSwitchHighMeansUp = true;

    inline constexpr std::uint16_t kSwitchLowThreshold =
        static_cast<std::uint16_t>((CHANNEL_MIN + CHANNEL_CENTER) / 2U);
    inline constexpr std::uint16_t kSwitchHighThreshold =
        static_cast<std::uint16_t>((CHANNEL_CENTER + CHANNEL_MAX) / 2U);

    static_assert(kLeftSwitchChannel < sbus::kChannelCount);
    static_assert(kRightSwitchChannel < sbus::kChannelCount);
    static_assert(kLeftSwitchChannel != kRightSwitchChannel);
} // namespace rc::config
