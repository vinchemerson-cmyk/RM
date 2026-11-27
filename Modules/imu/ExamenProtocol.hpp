#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace imu::examen
{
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

    class PitchParser
    {
    public:
        void Reset() { used_ = 0; }

        // 保留跨 DMA 块的半帧，并在丢字节或 CRC 错误时逐字节重新寻找帧头。
        bool Push(std::uint8_t byte, float& pitchDeg)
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

                if (type == kEulerType)
                {
                    const int raw = (static_cast<int>(bytes_[6]) << 8) | bytes_[5];
                    const int pitch = raw >= 32768 ? raw - 65536 : raw;
                    Discard(size);
                    if (pitch >= -9000 && pitch <= 9000)
                    {
                        pitchDeg = 0.01F * static_cast<float>(pitch);
                        return true;
                    }
                    continue;
                }
                Discard(size);
            }
            return false;
        }

    private:
        static constexpr std::size_t FrameSize(std::uint8_t type)
        {
            switch (type)
            {
                case 0xA1U: case kEulerType: return 10U;
                case 0xA2U: return 16U;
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
}
