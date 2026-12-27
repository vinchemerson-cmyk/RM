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

    /** @brief ZYX 欧拉运动学：将随枪管俯仰/横滚的 IMU 本体系角速度 (deg/s) 投影为世界系航向导数 (deg/s)。 */
    inline bool WorldYawRateFromBodyGyroDps(float rollDeg, float pitchDeg, float bodyRateYDps, float bodyRateZDps,
                                            float& worldYawRateDps)
    {
        if (!std::isfinite(rollDeg) || !std::isfinite(pitchDeg) ||
            !std::isfinite(bodyRateYDps) || !std::isfinite(bodyRateZDps) ||
            std::fabs(pitchDeg) >= 85.0F)
        {
            return false;
        }
        const float rollRad  = rollDeg * angleMath::kDegToRad;
        const float pitchRad = pitchDeg * angleMath::kDegToRad;
        const float cosPitch = std::cos(pitchRad);
        if (std::fabs(cosPitch) < 1e-3F)
            return false;
        worldYawRateDps = (std::sin(rollRad) * bodyRateYDps + std::cos(rollRad) * bodyRateZDps) / cosPitch;
        return std::isfinite(worldYawRateDps) && std::fabs(worldYawRateDps) <= 3600.0F;
    }

    /**
     * @brief 优先使用 EXAMEN A2 原生陀螺仪解算低延迟对地偏航角速度；若 A2 离线或极性持续异常则平滑回退至 A3 差分。
     */
    class InertialYawRateResolver
    {
    public:
        void Reset()
        {
            mismatch_frames_  = 0U;
            last_gyro_tick_   = 0U;
            gyro_rejected_    = false;
        }

        float Resolve(bool gyroFresh, uint32_t gyroTick, float rollDeg, float pitchDeg,
                      float bodyRateYDps, float bodyRateZDps, float eulerRateDps, float yawToHeadingSign)
        {
            if (!gyroFresh || gyro_rejected_)
                return eulerRateDps;
            float rawGyroWorldDps = 0.0F;
            if (!WorldYawRateFromBodyGyroDps(rollDeg, pitchDeg, bodyRateYDps, bodyRateZDps, rawGyroWorldDps))
                return eulerRateDps;
            const float signedGyroDps = yawToHeadingSign * rawGyroWorldDps;
            if (gyroTick != last_gyro_tick_)
            {
                last_gyro_tick_ = gyroTick;
                if (std::fabs(eulerRateDps) >= 25.0F && std::fabs(signedGyroDps) >= 25.0F)
                {
                    if (signedGyroDps * eulerRateDps < 0.0F)
                    {
                        if (++mismatch_frames_ >= 4U)
                        {
                            gyro_rejected_ = true;
                            return eulerRateDps;
                        }
                    }
                    else
                    {
                        mismatch_frames_ = 0U;
                    }
                }
            }
            return signedGyroDps;
        }

        [[nodiscard]] bool GyroRejected() const { return gyro_rejected_; }

    private:
        uint32_t mismatch_frames_{};
        uint32_t last_gyro_tick_{};
        bool     gyro_rejected_{};
    };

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
                        float maxLeadDeg, float dtS, float maxAccelDps2 = 0.0F)
            {
                if (!std::isfinite(headingDeg) || !std::isfinite(stick) || !std::isfinite(maxRateDps) ||
                    !std::isfinite(maxLeadDeg) || !std::isfinite(dtS) || !std::isfinite(maxAccelDps2) ||
                    referenceEpoch == 0U || maxRateDps < 0.0F || maxAccelDps2 < 0.0F ||
                    maxLeadDeg <= 0.0F || maxLeadDeg >= 180.0F || dtS <= 0.0F || dtS > 0.05F)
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
                const float desiredRate = std::clamp(stick, -1.0F, 1.0F) * maxRateDps;
                if (stick == 0.0F || maxAccelDps2 == 0.0F)
                {
                    rate_dps_ = desiredRate;
                }
                else
                {
                    const float maxDeltaRate = maxAccelDps2 * dtS;
                    rate_dps_ += std::clamp(desiredRate - rate_dps_, -maxDeltaRate, maxDeltaRate);
                }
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
