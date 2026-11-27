/** @file FSi6x.hpp @brief 无硬件依赖的 SBUS 帧解码和字节流重同步。 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace rc::sbus
{
    inline constexpr std::size_t kFrameLength = 25U;
    inline constexpr std::size_t kChannelCount = 16U;
    inline constexpr std::uint8_t kFrameHead = 0x0FU;
    inline constexpr std::uint8_t kFrameEnd = 0x00U;
    inline constexpr std::uint8_t kFlagFrameLost = 1U << 2U;
    inline constexpr std::uint8_t kFlagFailsafe = 1U << 3U;

    struct Frame
    {
        std::array<std::uint16_t, kChannelCount> channels{};
        std::uint8_t flags{};
    };

    /** @brief 把一帧标准 SBUS分别切割,存入每个通道中；失帧、failsafe 或格式错误时不修改 output。 */
    inline bool DecodeFrame(const std::uint8_t* bytes, const std::size_t size, Frame& output)
    {
        if (bytes == nullptr || size != kFrameLength || bytes[0] != kFrameHead ||
            bytes[24] != kFrameEnd ||
            (bytes[23] & (kFlagFrameLost | kFlagFailsafe)) != 0U)
            return false;

        Frame decoded{};
        decoded.flags = bytes[23];
        for (std::size_t channel = 0U; channel < kChannelCount; ++channel)
        {
            const std::size_t   bitOffset = channel * 11U;
            const std::size_t   byteIndex = 1U + bitOffset / 8U;
            const unsigned      shift     = bitOffset % 8U;
            const std::uint32_t packed    =
                static_cast<std::uint32_t>(bytes[byteIndex]) |
                (static_cast<std::uint32_t>(bytes[byteIndex + 1U]) << 8U) |
                (static_cast<std::uint32_t>(bytes[byteIndex + 2U]) << 16U);
            decoded.channels[channel] = static_cast<std::uint16_t>((packed >> shift) & 0x07FFU);
        }

        output = decoded;
        return true;
    }

    /** @brief 接收长度可变的 UART DMA 数据，自动查找帧头并保留跨回调残帧。 */
    class StreamParser
    {
    public:
        void Reset()
        {
            used_ = 0U;
        }

        /** @return 解出的帧数；output 保存本次数据中的最后一帧。 */
        std::size_t Push(const std::uint8_t* bytes, std::size_t size, Frame& output)
        {
            if (bytes == nullptr)
                return 0U;

            std::size_t frameCount = 0U;
            for (std::size_t i = 0U; i < size; ++i)
            {
                if (used_ == 0U && bytes[i] != kFrameHead)
                    continue;

                pending_[used_++] = bytes[i];
                if (used_ < kFrameLength)
                    continue;

                Frame decoded{};
                if (DecodeFrame(pending_.data(), pending_.size(), decoded))
                {
                    output = decoded;
                    ++frameCount;
                    used_ = 0U;
                }
                else
                {
                    Resynchronize();
                }
            }
            return frameCount;
        }

    private:
        void Resynchronize()
        {
            std::size_t nextHead = 1U;
            while (nextHead < used_ && pending_[nextHead] != kFrameHead)
                ++nextHead;

            if (nextHead == used_)
            {
                used_ = 0U;
                return;
            }

            used_ -= nextHead;
            std::memmove(pending_.data(), pending_.data() + nextHead, used_);
        }

        std::array<std::uint8_t, kFrameLength> pending_{};
        std::size_t used_{};
    };
} // namespace rc::sbus
