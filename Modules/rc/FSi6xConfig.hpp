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
    // SBUS 数组从零起算，摇杆依次为右 X、右 Y、左 X、左 Y。
    inline constexpr auto kStickChannels = std::to_array<std::uint8_t>({0U, 1U, 3U, 2U});
    static_assert(kStickChannels.size() == CHANNEL_COUNT);

    // 发射机通道 CH7 到 CH10 对应数组索引 6 到 9。
    inline constexpr std::uint8_t kSWASwitchChannel = 6U;
    inline constexpr std::uint8_t kSWBSwitchChannel = 7U;
    inline constexpr std::uint8_t kSWCSwitchChannel = 8U;
    inline constexpr std::uint8_t kSWDSwitchChannel = 9U;
    inline constexpr bool kSwitchHighMeansUp = false;
    inline constexpr bool kRightSwitchHighMeansUp = false;

    inline constexpr std::uint16_t kSwitchLowThreshold =
        (CHANNEL_MIN + CHANNEL_CENTER) / 2U;
    inline constexpr std::uint16_t kSwitchHighThreshold =
        (CHANNEL_CENTER + CHANNEL_MAX) / 2U;

} // namespace rc::config
