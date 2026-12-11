/** @file yaw_control.h @brief 惯性航向目标；失效或参考系重建时对齐当前枪口朝向。 */
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include "algorithm/angle_math.h"

namespace gimbal
{
    enum class YawFeedbackSource { MotorEncoder, WheelOdometry, Examen };

    constexpr YawFeedbackSource SelectYawFeedback(bool spinImuReady, bool odometryReady)
    {
        if (spinImuReady)
            return YawFeedbackSource::Examen;
        return odometryReady ? YawFeedbackSource::WheelOdometry : YawFeedbackSource::MotorEncoder;
    }

    struct WorldYaw
    {
        float heading_deg{};//世界系航向角
        float rate_dps{};//世界系航向角速度
    };

    inline WorldYaw ComposeWorldYaw(float bodyDeg, float bodyRateDps, float relativeDeg, float relativeRateDps)
    {
        return {.heading_deg = angleMath::Wrap180(bodyDeg + relativeDeg), .rate_dps = bodyRateDps + relativeRateDps};
    }

    class InertialYawTarget
    {
        public:
            void Reset()
            {
                ready_      = false;
                target_deg_ = rate_dps_ = 0.0F;
            }

            bool Update(float headingDeg, uint32_t referenceEpoch, float stick, float maxRateDps,
                        float maxLeadDeg, float    dtS)
            {
                if (!std::isfinite(headingDeg) || !std::isfinite(stick) || !std::isfinite(maxRateDps) ||
                    !std::isfinite(maxLeadDeg) || !std::isfinite(dtS) || referenceEpoch == 0U ||
                    maxRateDps < 0.0F || maxLeadDeg <= 0.0F || maxLeadDeg >= 180.0F || dtS <= 0.0F || dtS > 0.05F)
                {
                    Reset();
                    return false;
                }
                if (!ready_ || epoch_ != referenceEpoch)
                {
                    target_deg_ = headingDeg;
                    rate_dps_   = 0.0F;
                    epoch_      = referenceEpoch;
                    ready_      = true;
                    return true;
                }
                rate_dps_         = std::clamp(stick, -1.0F, 1.0F) * maxRateDps;
                const float error = angleMath::Wrap180(target_deg_ - headingDeg) + rate_dps_ * dtS;
                target_deg_       = headingDeg + std::clamp(error, -maxLeadDeg, maxLeadDeg);
                return true;
            }

            [[nodiscard]] bool  Ready() const { return ready_; }
            [[nodiscard]] float Target() const { return target_deg_; }
            [[nodiscard]] float Rate() const { return rate_dps_; }

        private:
            float    target_deg_{}, rate_dps_{};
            uint32_t epoch_{};
            bool     ready_{};
    };
}
