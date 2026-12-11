#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "algorithm/angle_math.h"

namespace imu::examen
{
    inline constexpr std::uint8_t kAngularRateType = 0xA2U;
    inline constexpr std::uint8_t kEulerType = 0xA3U;

    constexpr std::uint8_t Crc(const std::uint8_t* data, std::size_t size)
    {
        std::uint8_t crc = 0xFFU;
        for (std::size_t i = 0; i < size; ++i)
        {
            crc ^= data[i];
            for (unsigned bit = 0; bit < 8U; ++bit)
                crc = (crc >> 1U) ^ ((crc & 1U) ? 0x8CU : 0U);
        }
        return crc;
    }

    template <std::size_t N>
    constexpr auto Command(std::uint8_t type, const std::array<std::uint8_t, N>& payload)
    {
        std::array<std::uint8_t, N + 4U> frame{0x36U, 0xAFU, type};
        for (std::size_t i = 0; i < N; ++i)
            frame[i + 3U] = payload[i];
        frame.back() = Crc(frame.data(), frame.size() - 1U);
        return frame;
    }

    //姿态
    struct EulerFrame
    {
        float roll_deg{};
        float pitch_deg{};
        float yaw_deg{};
    };

    //角速度
    struct AngularRateFrame
    {
        std::array<float, 3> body_dps{};
        bool valid{};
    };

    /** @brief 解码 A3 欧拉角，可选输出 A2 三轴角速度。 */
    class EulerParser
    {
    public:
        void Reset() { used_ = 0; }

        // 保留跨 DMA 块的半帧，并在丢字节或 CRC 错误时逐字节重新寻找帧头。
        bool Push(std::uint8_t byte, EulerFrame& euler, AngularRateFrame* angularRate = nullptr)
        {
            bytes_[used_++] = byte;
            while (used_ != 0U)
            {
                if (bytes_[0] != 0x36U || (used_ >= 2U && bytes_[1] != 0xAFU))
                {
                    Discard(1U);
                    continue;
                }
                if (used_ < 3U)
                    return false;

                const std::uint8_t type = bytes_[2];
                const std::size_t size = FrameSize(type);
                if (size == 0U || (used_ >= size && Crc(bytes_.data(), size - 1U) != bytes_[size - 1U]))
                {
                    Discard(1U);
                    continue;
                }
                if (used_ < size)
                    return false;

                if (type == kAngularRateType && angularRate != nullptr)
                {
                    for (std::size_t axis = 0; axis < angularRate->body_dps.size(); ++axis)
                        angularRate->body_dps[axis] = 0.001F * static_cast<float>(ReadInt32(bytes_.data() + 3U + 4U * axis));
                    angularRate->valid = true;
                }

                if (type == kEulerType)
                {
                    const int roll_raw = ReadCentidegrees(bytes_[3], bytes_[4]);
                    const int pitch_raw = ReadCentidegrees(bytes_[5], bytes_[6]);
                    const int yaw_raw = ReadCentidegrees(bytes_[7], bytes_[8]);
                    Discard(size);
                    if (pitch_raw >= -9000 && pitch_raw <= 9000 &&
                        roll_raw >= -18000 && roll_raw <= 18000 &&
                        yaw_raw >= -18000 && yaw_raw <= 18000)
                    {
                        euler.roll_deg = 0.01F * static_cast<float>(roll_raw);
                        euler.pitch_deg = 0.01F * static_cast<float>(pitch_raw);
                        euler.yaw_deg = 0.01F * static_cast<float>(yaw_raw);
                        return true;
                    }
                    continue;
                }
                Discard(size);
            }
            return false;
        }

    private:
        static std::int32_t ReadInt32(const std::uint8_t* bytes)
        {
            const auto raw = static_cast<std::uint32_t>(bytes[0]) |
                             (static_cast<std::uint32_t>(bytes[1]) << 8U) |
                             (static_cast<std::uint32_t>(bytes[2]) << 16U) |
                             (static_cast<std::uint32_t>(bytes[3]) << 24U);
            return static_cast<std::int32_t>(raw); // C++20 定义为同余的有符号值。
        }

        static int ReadCentidegrees(std::uint8_t low, std::uint8_t high)
        {
            const int raw = (static_cast<int>(high) << 8) | low;
            return raw >= 32768 ? raw - 65536 : raw;
        }

        static constexpr std::size_t FrameSize(std::uint8_t type)
        {
            switch (type)
            {
                case 0xA1U: case kEulerType: return 10U;
                case kAngularRateType: return 16U;
                case 0xA4U: return 12U;
                case 0xA5U: return 8U;
                case 0xA8U: case 0x95U: return 6U;
                case 0x93U: return 5U;
                case 0x97U: return 11U;
                default: return 0U;
            }
        }

        void Discard(std::size_t count)
        {
            for (std::size_t i = count; i < used_; ++i)
                bytes_[i - count] = bytes_[i];
            used_ -= count;
        }

        std::array<std::uint8_t, 16U> bytes_{};
        std::size_t used_{};
    };

    /** @brief 把 ±180° 的绝对 yaw 展开为连续航向，并用相邻帧差分得到角速度。 */
    class HeadingTracker
    {
    public:
        struct Output
        {
            float heading_deg{};
            float rate_dps{};
            std::uint32_t reference_epoch{};
        };

        Output Update(float yaw_deg, float dt_s, bool reanchor = false)
        {
            if (!std::isfinite(yaw_deg) || !std::isfinite(dt_s) || dt_s <= 0.0F || dt_s > 0.05F)
                return {heading_deg_, 0.0F, reference_epoch_};

            if (reference_epoch_ == 0U)
            {
                heading_deg_      = yaw_deg;
                previous_yaw_deg_ = yaw_deg;
                rate_dps_         = 0.0F;
                reference_epoch_  = 1U;
                return {heading_deg_, rate_dps_, reference_epoch_};
            }

            const float delta = angleMath::Wrap180(yaw_deg - previous_yaw_deg_);
            if (reanchor || std::fabs(delta) > kResetJumpDeg)
            {
                // 传感器重启或航向被重设：重新锚定，并通知控制器重建目标。
                heading_deg_ = yaw_deg;
                rate_dps_    = 0.0F;
                if (++reference_epoch_ == 0U)
                    ++reference_epoch_;
            }
            else
            {
                heading_deg_ += delta;
                // EXAMEN 输出已滤波，这里只做航向差分，不再叠加低通。
                rate_dps_ = delta / dt_s;
            }
            previous_yaw_deg_ = yaw_deg;
            return {heading_deg_, rate_dps_, reference_epoch_};
        }

        void Reset()
        {
            heading_deg_ = previous_yaw_deg_ = rate_dps_ = 0.0F;
            reference_epoch_ = 0U;
        }

    private:
        static constexpr float kResetJumpDeg = 90.0F;
        float heading_deg_{};
        float previous_yaw_deg_{};
        float rate_dps_{};
        std::uint32_t reference_epoch_{};
    };
}
