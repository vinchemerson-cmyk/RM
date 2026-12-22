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
        float angle_gain_per_s{6.5F};
        float rate_feedback_gain{0.2F};
        float deadband_deg{1.0F};
        float alignment_deg{};
        float max_yaw_dps{360.0F};
        float acceleration_dps2{720.0F};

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

    inline bool YawEncoderFeedbackFresh(const YawFollowState& state, uint32_t elapsedMs,
                                        uint32_t timeoutMs = kYawFollowEncoderTimeoutMs)
    {
        return state.version == kYawFollowVersion &&
               (state.flags & kYawFollowEncoderValid) != 0U &&
               state.relative_yaw_cdeg >= -18000 && state.relative_yaw_cdeg <= 18000 &&
               static_cast<uint64_t>(state.encoder_age_ms) + elapsedMs + kYawFollowTransportMarginMs <
               timeoutMs;
    }

    inline bool FollowFeedbackFresh(const YawFollowState& state, uint32_t elapsedMs)
    {
        return YawEncoderFeedbackFresh(state, elapsedMs, kYawFollowTimeoutMs) &&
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

    inline bool YawOdometryValid(const YawOdometry& odometry)
    {
        return odometry.version == kYawOdometryVersion && odometry.epoch != 0U &&
               odometry.heading_cdeg >= -18000 && odometry.heading_cdeg <= 18000;
    }

    inline bool HeadingTargetMatchesOdometry(const YawFollowState& state, uint16_t epoch)
    {
        return epoch != 0U && state.odometry_epoch == epoch &&
               (state.flags & (kYawFollowHeadingTargetValid | kYawFollowInertialTarget)) == kYawFollowHeadingTargetValid &&
               state.target_world_yaw_cdeg >= -18000 && state.target_world_yaw_cdeg <= 18000;
    }
    
    // 原地实测 30° 和 90° 转向，记录超调量与稳定时间。
    inline float HeadingFollowRate(const FollowConfig& config, float targetDeg, float headingDeg,
                                   float measuredYawRateDps)
    {
        const float error = angleMath::Wrap180(targetDeg - headingDeg);
        // 连续死区：跨过 ±deadband_deg 从 0 平滑起坡，避免边界阶跃触发底盘极限环抖动。
        const float effectiveError = std::fabs(error) > config.deadband_deg
                                         ? error - std::copysign(config.deadband_deg, error)
                                         : 0.0F;
        const float positionRate = config.angle_gain_per_s * effectiveError;
        // 进入航向死区后仍抑制残余转速，静止附近忽略轮速估算的微小抖动。
        constexpr float kYawRateDeadbandDps = 1.0F;
        const float dampingRate = std::fabs(measuredYawRateDps) > kYawRateDeadbandDps
                                      ? config.rate_feedback_gain * measuredYawRateDps
                                      : 0.0F;
        return std::clamp(positionRate - dampingRate, -config.max_yaw_dps, config.max_yaw_dps);
    }

    // 仅用于 GimbalFrame。反馈与目标共用上板惯性零点，不向轮速里程计注入航向。
    struct InertialFollow
    {
        bool valid{};
        float heading_deg{};
        float rate_dps{};
        float rate_error_dps{};
        float translation_scale{1.0F};
        float yaw_request_dps{};

        bool Update(const YawFollowState& frame, uint32_t ageMs, float sign, float offsetDeg,
                    const FollowConfig& config, float dt, bool wheelsValid, float wheelRateDps)
        {
            if (!FollowFeedbackFresh(frame, ageMs) ||
                (frame.flags & (kYawFollowInertialTarget | kYawFollowHeadingTargetValid)) != kYawFollowInertialTarget ||
                frame.odometry_epoch != 0U || std::abs(int(frame.world_yaw_cdeg)) > 18000 ||
                std::abs(int(frame.target_world_yaw_cdeg)) > 18000 ||
                !std::isfinite(dt) || dt <= 0.0F || dt > 0.05F)
            {
                *this = {};
                return false;
            }
            const float relative = sign * frame.relative_yaw_cdeg * 0.01F + offsetDeg;
            heading_deg = angleMath::Wrap180(frame.world_yaw_cdeg * 0.01F - relative);
            rate_dps = (int(frame.world_yaw_rate_ddps) - int(frame.relative_rate_ddps)) * 0.1F;
            // 拒绝明显超出底盘运动范围的速率，避免错误反馈推动平移矢量持续旋转。
            if (std::fabs(rate_dps) > 2.0F * config.max_yaw_dps)
            {
                *this = {};
                return false;
            }
            valid = true;
            // 低通滤掉不同采样时刻的短暂偏差。偏航不一致只能作为打滑迹象。
            constexpr float kFilterS = 0.08F;
            constexpr float kStartDps = 45.0F, kFullDps = 120.0F;
            if (wheelsValid && std::isfinite(wheelRateDps))
                rate_error_dps += dt / (kFilterS + dt) * (wheelRateDps - rate_dps - rate_error_dps);
            else
                rate_error_dps = 0.0F;
            translation_scale = 1.0F - 0.25F * std::clamp((std::fabs(rate_error_dps) - kStartDps) /
                                                         (kFullDps - kStartDps), 0.0F, 1.0F);

            const float target = frame.target_world_yaw_cdeg * 0.01F;
            const float error = angleMath::Wrap180(target - heading_deg);
            const float remaining = std::max(0.0F, std::fabs(error) - config.deadband_deg);
            yaw_request_dps = HeadingFollowRate(config, target, heading_deg, rate_dps);
            // 只限制沿误差方向的指令，保留反向阻尼。留 20% 减速裕量。
            if (yaw_request_dps * error > 0.0F)
            {
                const float cap = std::sqrt(2.0F * 0.8F * config.acceleration_dps2 * remaining);
                yaw_request_dps = std::clamp(yaw_request_dps, -cap, cap);
            }
            return true;
        }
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
