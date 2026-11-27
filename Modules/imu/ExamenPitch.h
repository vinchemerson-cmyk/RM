#pragma once

#include <cstdint>

namespace imu::examen
{
    struct PitchSample
    {
        float pitch_deg{};
        std::uint32_t tick{};
        bool valid{};
    };

    inline constexpr std::uint32_t kPitchTimeoutMs = 50U;

    void CreateTask();
    bool LatestPitch(PitchSample& sample);
}
