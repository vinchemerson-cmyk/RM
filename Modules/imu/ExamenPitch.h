#pragma once

#include <array>
#include <cstdint>

namespace imu::examen
{
    struct PitchSample
    {
        float pitch_deg{};
        std::uint32_t tick{};
        bool valid{};
    };

    struct EulerSample
    {
        float roll_deg{};
        float pitch_deg{};
        float yaw_deg{};
        float heading_deg{};      // 连续航向，参考系重建后从当前 yaw 重新开始。
        float heading_rate_dps{}; // EXAMEN yaw 差分，未额外滤波。
        std::uint32_t reference_epoch{};
        std::uint32_t tick{};
        bool valid{};
    };

    inline constexpr std::uint32_t kEulerTimeoutMs = 50U;

    struct AngularRateSample
    {
        std::array<float, 3> body_dps{};
        std::uint32_t tick{};
        bool valid{};
    };

    // 上板只订阅 A3，下板另外订阅 A2。
    void CreateTask(bool subscribeAngularRate = false);
    bool LatestAngularRate(AngularRateSample& sample);
    bool LatestEuler(EulerSample& sample);
    bool LatestPitch(PitchSample& sample);
}
