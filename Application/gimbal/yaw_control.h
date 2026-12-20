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

    /** @brief 将惯性/世界系航向目标投影到底盘轮式里程计坐标系，保持跟随目标对齐且不受单轴扰动误触发。 */
    inline float ProjectOdometryFollowTargetDeg(float odometryWorldHeadingDeg, float targetHeadingDeg,
                                                float actualHeadingDeg)
    {
        return angleMath::Wrap180(odometryWorldHeadingDeg + angleMath::Wrap180(targetHeadingDeg - actualHeadingDeg));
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

            /** @brief 跟踪外部给定世界系航向目标与角速度前馈（如视觉自瞄 0x10），沿最短弧限幅防跳变。 */
            bool TrackExternal(float headingDeg, float desiredTargetDeg, float desiredRateDps,
                               uint32_t referenceEpoch, float maxRateDps, float maxLeadDeg)
            {
                if (!std::isfinite(headingDeg) || !std::isfinite(desiredTargetDeg) ||
                    !std::isfinite(desiredRateDps) || !std::isfinite(maxRateDps) ||
                    !std::isfinite(maxLeadDeg) || referenceEpoch == 0U ||
                    maxRateDps < 0.0F || maxLeadDeg <= 0.0F || maxLeadDeg >= 180.0F)
                {
                    Reset();
                    return false;
                }
                const float error = angleMath::Wrap180(desiredTargetDeg - headingDeg);
                target_deg_       = headingDeg + std::clamp(error, -maxLeadDeg, maxLeadDeg);
                rate_dps_         = std::clamp(desiredRateDps, -maxRateDps, maxRateDps);
                epoch_            = referenceEpoch;
                ready_            = true;
                return true;
            }

            /** @brief 松杆瞬时按给定减速度将目标收紧至短距刹车终点，清除转动残留超前量。 */
            bool AnchorBrake(float headingDeg, float speedDps, uint32_t referenceEpoch,
                             float brakeAccelDps2, float maxLeadDeg)
            {
                if (!ready_ || epoch_ != referenceEpoch || !std::isfinite(headingDeg) ||
                    !std::isfinite(speedDps) || !std::isfinite(brakeAccelDps2) ||
                    !std::isfinite(maxLeadDeg) || brakeAccelDps2 <= 0.0F ||
                    maxLeadDeg <= 0.0F || maxLeadDeg >= 180.0F)
                {
                    return false;
                }
                const float stopLead = (speedDps * std::fabs(speedDps)) / (2.0F * brakeAccelDps2);
                target_deg_ = headingDeg + std::clamp(stopLead, -maxLeadDeg, maxLeadDeg);
                rate_dps_   = 0.0F;
                return true;
            }

            // 相对车身正前方回正，沿最短弧推进目标；到达零位后不再注入速度前馈。
            bool Home(float angle, float relative, uint32_t epoch, float rate, float lead, float dt)
            {
                if (!std::isfinite(relative) || !std::isfinite(angle) || !std::isfinite(rate) ||
                    rate <= 0.0F || !std::isfinite(dt) || dt <= 0.0F)
                {
                    Reset();
                    return false;
                }
                const float previous  = ready_ && epoch_ == epoch ? target_deg_ : angle;
                const float remaining = angleMath::Wrap180(angle - relative - previous);
                const float step      = rate * dt;
                if (!Update(angle, epoch, std::clamp(remaining / step, -1.0F, 1.0F), rate, lead, dt))
                    return false;
                rate_dps_ = std::fabs(remaining) <= step ? 0.0F :
                            std::clamp((target_deg_ - previous) / dt, -rate, rate);
                return true;
            }

        private:
            float    target_deg_{}, rate_dps_{};
            uint32_t epoch_{};
            bool     ready_{};
    };
}
