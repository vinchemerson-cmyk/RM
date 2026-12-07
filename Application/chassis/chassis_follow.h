/**
 * @file chassis_follow.h
 * @brief 底盘上的偏角跟随、角速度修正与平移坐标转换。
 */

#pragma once
#include <algorithm>
#include <cmath>
#include "RobotCommand.hpp"
#include "algorithm/angle_math.h"

namespace chassis
{
    struct FollowConfig
    {
        float angle_gain_per_s{1.5F};
        float rate_feedback_gain{0.2F};
        float deadband_deg{1.0F};
        float alignment_deg{};
        float max_yaw_dps{180.0F};
        float acceleration_dps2{15.0F};

        [[nodiscard]] bool IsValid() const
        {
            return std::isfinite(angle_gain_per_s) && angle_gain_per_s > 0.0F &&
                   std::isfinite(rate_feedback_gain) && rate_feedback_gain >= 0.0F &&
                   std::isfinite(deadband_deg) && deadband_deg >= 0.0F && deadband_deg < 180.0F &&
                   std::isfinite(alignment_deg) && std::fabs(alignment_deg) <= 180.0F &&
                   std::isfinite(max_yaw_dps) && max_yaw_dps > 0.0F &&
                   std::isfinite(acceleration_dps2) && acceleration_dps2 > 0.0F;
        }
    };

    inline bool YawEncoderFeedbackFresh(const YawFollowState& state, uint32_t elapsedMs)
    {
        return state.version == kYawFollowVersion &&
               (state.flags & kYawFollowEncoderValid) != 0U &&
               state.relative_yaw_cdeg >= -18000 && state.relative_yaw_cdeg <= 18000 &&
               static_cast<uint64_t>(state.encoder_age_ms) + elapsedMs + kYawFollowTransportMarginMs <
               kYawFollowTimeoutMs;
    }

    inline bool FollowFeedbackFresh(const YawFollowState& state, uint32_t elapsedMs)
    {
        return YawEncoderFeedbackFresh(state, elapsedMs) &&
               (state.flags & kYawFollowRequiredFlags) == kYawFollowRequiredFlags &&
               static_cast<uint64_t>(state.imu_age_ms) + elapsedMs + kYawFollowTransportMarginMs < kYawFollowTimeoutMs;
    }

    inline bool GimbalToChassis(float relativeYawDeg, float forward, float left, float& vx, float& vy)
    {
        vx = vy = 0.0F;
        if (!std::isfinite(relativeYawDeg) || !std::isfinite(forward) || !std::isfinite(left))
            return false;
        const float radians = angleMath::Wrap180(relativeYawDeg) * angleMath::kDegToRad;
        vx                  = std::cos(radians) * forward - std::sin(radians) * left;
        vy                  = std::sin(radians) * forward + std::cos(radians) * left;
        return std::isfinite(vx) && std::isfinite(vy);
    }

    class YawIncrementFollower
    {
        public:
            void Reset()
            {
                ready_ = false;
                remaining_deg_ = 0.0F;
            }

            // 云台相对车体的转角是输入，四轮估算的车体转角是位置反馈。
            float Update(const FollowConfig& config, float gimbalDeg, float chassisDeltaDeg)
            {
                if (ready_)
                {
                    const float gimbalDeltaDeg = angleMath::Wrap180(gimbalDeg - previous_gimbal_deg_);
                    remaining_deg_ += gimbalDeltaDeg - chassisDeltaDeg;
                }
                previous_gimbal_deg_ = gimbalDeg;
                ready_ = true;

                // 只对单次编码器差值解回绕，累计欠转角可超过半圈。
                if (std::fabs(remaining_deg_) <= config.deadband_deg)
                    return 0.0F;
                return std::clamp(config.angle_gain_per_s * remaining_deg_, -config.max_yaw_dps, config.max_yaw_dps);
            }

        private:
            bool ready_{};
            float previous_gimbal_deg_{};
            float remaining_deg_{};
    };

    class YawFollower
    {
        public:
            void Reset() { output_ = 0.0F; }

            /**
             *
             * @param config 跟随时的一些增益信息
             * @param relativeYawDeg 相对偏航角
             * @param gimbalYawRateDps 云台yaw旋转速度
             * @param chassisYawRateDps 底盘yaw旋转速度
             * @param dtS 控制周期
             * @param output 输出
             * @return
             */
            bool Update(const FollowConfig& config, float            relativeYawDeg, float gimbalYawRateDps,
                        float               chassisYawRateDps, float dtS, float&           output)
            {
                output = 0.0F;
                if (!config.IsValid() || !std::isfinite(relativeYawDeg) || !std::isfinite(gimbalYawRateDps) ||
                    !std::isfinite(chassisYawRateDps) || !std::isfinite(dtS) || dtS <= 0.0F || dtS > 0.05F)
                {
                    Reset();
                    return false;
                }
                float error = angleMath::Wrap180(relativeYawDeg - config.alignment_deg);
                error       = std::fabs(error) <= config.deadband_deg
                                  ? 0.0F
                                  : error - std::copysign(config.deadband_deg, error);
                const float reference = std::clamp(gimbalYawRateDps + config.angle_gain_per_s * error,
                                                   -config.max_yaw_dps, config.max_yaw_dps);
                const float requested = std::clamp(reference + config.rate_feedback_gain *
                                                   (reference - chassisYawRateDps),
                                                   -config.max_yaw_dps, config.max_yaw_dps);
                const float step = config.acceleration_dps2 * dtS;
                output_          += std::clamp(requested - output_, -step, step);
                output           = output_;
                return true;
            }

        private:
            float output_{};
    };
}
