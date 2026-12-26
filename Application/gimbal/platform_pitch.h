#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include "motor/target.h"

namespace gimbal
{
    enum class FoldCommand
    {
        Disabled,
        Neutral,//基准位
        Fold,
        Unfold
    };

    // 折叠前先锁止并回正 Yaw，按实际反馈时间戳计满稳态驻留时间后放行折叠。
    struct FoldAlignment
    {
        bool     locked{}, aligned{}, settling{};
        uint32_t firstTick{};

        void Select(FoldCommand command, bool folded, bool unfolded)
        {
            if (command == FoldCommand::Fold || folded)
                locked = true;
            else if (command == FoldCommand::Unfold && unfolded)
                locked = false;
            if (!locked)
                aligned = settling = false;
        }

        bool Update(bool valid, float errorDeg, float speedDps, uint32_t tick, uint32_t dwellTicks,
                    float toleranceDeg, float maxSpeedDps, float abortErrorDeg = 8.0F)
        {
            if (!locked || !valid || !std::isfinite(errorDeg) || !std::isfinite(speedDps))
            {
                aligned = settling = false;
                return false;
            }
            // 放行折叠后锁存 aligned，忽略折叠臂反作用力矩带来的 Yaw 瞬时角速度抖动，
            // 仅在 Yaw 被外力撞偏超过 abortErrorDeg 时才急停中断折叠。
            if (aligned)
            {
                const float releaseLimit = std::max(toleranceDeg, abortErrorDeg);
                if (std::fabs(errorDeg) > releaseLimit)
                {
                    aligned = settling = false;
                    return false;
                }
                return true;
            }
            if (std::fabs(errorDeg) > toleranceDeg || std::fabs(speedDps) > maxSpeedDps)
            {
                aligned = settling = false;
                return false;
            }
            if (!settling)
            {
                firstTick = tick;
                settling  = true;
            }
            aligned = tick - firstTick >= dwellTicks;
            return aligned;
        }
    };

    // 支持质心水平偏移与高度偏移（cos + sin 项）。姿态无效时仅保留原位置环。
    inline float PitchGravityNm(float horizontalNm, float levelDeg, bool fresh, float pitchDeg,
                                float sineNm = 0.0F)
    {
        const float relativeDeg = pitchDeg - levelDeg;
        if (!fresh || (horizontalNm == 0.0F && sineNm == 0.0F) ||
            !std::isfinite(horizontalNm) || !std::isfinite(sineNm) ||
            !std::isfinite(relativeDeg) || std::fabs(relativeDeg) >= 85.0F)
            return 0.0F;
        const float rad = relativeDeg * 0.01745329252F;
        return horizontalNm * std::cos(rad) + sineNm * std::sin(rad);
    }

    class PitchPresetHandoff
    {
    public:
        void Select(FoldCommand command, bool stickActive)
        {
            if (command != command_)
            {
                command_ = command;
                phase_ = Phase::Moving;
            }
            if (command_ == FoldCommand::Unfold && phase_ == Phase::Ready && stickActive)
                phase_ = Phase::Manual;
        }

        void Update(bool aimSettled, bool foldingSettled)
        {
            if ((command_ != FoldCommand::Fold && command_ != FoldCommand::Unfold) ||
                !aimSettled || !foldingSettled)
                return;
            if (phase_ == Phase::Moving)
                phase_ = Phase::Leveling;
            else if (phase_ == Phase::Leveling)
                phase_ = Phase::Ready;
        }

        [[nodiscard]] bool LevelAtEndpoint() const { return phase_ == Phase::Leveling || phase_ == Phase::Ready; }
        [[nodiscard]] bool Ready() const { return phase_ == Phase::Ready; }
        [[nodiscard]] bool ManualAim() const { return phase_ == Phase::Manual; }

    private:
        enum class Phase { Moving, Leveling, Ready, Manual };
        FoldCommand command_{FoldCommand::Disabled};
        Phase phase_{Phase::Moving};
    };

    struct UnfoldedAngleLimitConfig
    {
        bool  enabled{};
        float min_deg{-30.0F};
        float max_deg{30.0F};
    };

    struct MotorTargetBounds
    {
        float min_deg{};
        float max_deg{};
    };

    /**
     * @brief 根据 EXAMEN IMU 真实俯仰角阻断继续向外超限的摇杆指令，不注入额外虚拟回拉摇杆以免目标角持续积分跑飞。
     */
    inline float ClampStickForImuPitchLimit(bool limitActive, bool imuValid, float imuPitchDeg,
                                            float levelImuDeg, const UnfoldedAngleLimitConfig& cfg,
                                            int motorToPitchSign, float stick, float targetRateDps)
    {
        if (!limitActive || !cfg.enabled || !imuValid || motorToPitchSign == 0 ||
            !std::isfinite(imuPitchDeg) || !std::isfinite(levelImuDeg) ||
            !std::isfinite(stick) || !std::isfinite(targetRateDps) || targetRateDps <= 0.0F)
            return stick;

        const float clampedStick = std::clamp(stick, -1.0F, 1.0F);
        const float sign = motorToPitchSign > 0 ? 1.0F : -1.0F;
        const float pitch = imuPitchDeg - levelImuDeg;
        const float directedStick = clampedStick * sign;

        if (pitch >= cfg.max_deg && directedStick > 0.0F)
            return 0.0F;
        if (pitch <= cfg.min_deg && directedStick < 0.0F)
            return 0.0F;
        return clampedStick;
    }

    /**
     * @brief 将展开态 IMU [min_deg, max_deg] 软限位实时映射为当前电机连续角度坐标系下的允许目标区间。
     */
    inline std::optional<MotorTargetBounds> ComputeMotorTargetBoundsForImuPitchLimit(
        bool limitActive, bool imuValid, float currentMotorDeg, float imuPitchDeg,
        float levelImuDeg, const UnfoldedAngleLimitConfig& cfg,
        int motorToPitchSign, float motorDegPerImuDeg)
    {
        if (!limitActive || !cfg.enabled || !imuValid || motorToPitchSign == 0 ||
            !std::isfinite(currentMotorDeg) || !std::isfinite(imuPitchDeg) ||
            !std::isfinite(levelImuDeg) || !std::isfinite(motorDegPerImuDeg) ||
            motorDegPerImuDeg <= 0.0F || cfg.min_deg >= cfg.max_deg)
            return std::nullopt;

        const float signedGear = (motorToPitchSign > 0 ? 1.0F : -1.0F) * motorDegPerImuDeg;
        const float pitch      = imuPitchDeg - levelImuDeg;
        const float boundA     = currentMotorDeg + (cfg.min_deg - pitch) * signedGear;
        const float boundB     = currentMotorDeg + (cfg.max_deg - pitch) * signedGear;
        if (!std::isfinite(boundA) || !std::isfinite(boundB))
            return std::nullopt;
        return MotorTargetBounds{std::min(boundA, boundB), std::max(boundA, boundB)};
    }

    /**
     * @brief 将电机连续角度目标硬钳位在展开态 IMU [min_deg, max_deg] 映射边界内。
     */
    inline float ClampMotorTargetForImuPitchLimit(
        bool limitActive, bool imuValid, float currentMotorDeg, float targetMotorDeg,
        float imuPitchDeg, float levelImuDeg, const UnfoldedAngleLimitConfig& cfg,
        int motorToPitchSign, float motorDegPerImuDeg)
    {
        if (!std::isfinite(targetMotorDeg))
            return targetMotorDeg;
        const auto bounds = ComputeMotorTargetBoundsForImuPitchLimit(
            limitActive, imuValid, currentMotorDeg, imuPitchDeg, levelImuDeg,
            cfg, motorToPitchSign, motorDegPerImuDeg);
        if (!bounds)
            return targetMotorDeg;
        return std::clamp(targetMotorDeg, bounds->min_deg, bounds->max_deg);
    }

    /**
     * @brief 展开态到位后锁存 0° 编码器与连续角基准，供零点遥测与展开会话跟踪使用。
     * @note 预设折叠/展开需跨越约 320° 单圈行程，只在 Unfold 到位后才锁存展开零点。
     */
    class UnfoldedPitchReference
    {
    public:
        void Reset()
        {
            active_         = false;
            frozen_         = false;
            zero_raw_       = 0U;
            zero_epoch_     = 0U;
            zero_total_deg_ = 0.0F;
        }

        void Update(bool unfoldedCommand, bool endpointReady, bool manualAim,
                    bool feedbackValid, uint16_t raw, uint32_t epoch, float totalDeg)
        {
            if (!unfoldedCommand)
            {
                Reset();
                return;
            }
            if (!feedbackValid || !std::isfinite(totalDeg))
                return;
            if (active_ && epoch != zero_epoch_)
            {
                Reset();
                return;
            }
            if (manualAim)
            {
                if (!active_)
                {
                    zero_raw_       = raw;
                    zero_epoch_     = epoch;
                    zero_total_deg_ = totalDeg;
                    active_         = true;
                }
                frozen_ = true;
                return;
            }
            if (endpointReady && !frozen_)
            {
                zero_raw_       = raw;
                zero_epoch_     = epoch;
                zero_total_deg_ = totalDeg;
                active_         = true;
            }
        }

        [[nodiscard]] bool     Active() const { return active_; }
        [[nodiscard]] uint16_t ZeroRaw() const { return zero_raw_; }
        [[nodiscard]] float    ZeroTotalDeg() const { return zero_total_deg_; }

    private:
        bool     active_{};
        bool     frozen_{};
        uint16_t zero_raw_{};
        uint32_t zero_epoch_{};
        float    zero_total_deg_{};
    };

    /**
     * @brief 估计自瞄绝对对地俯仰对应的电机连续角水平零位基准 b_horizon = motor_deg - signed_gear * (imu_deg - level_deg)。
     * @note 首帧直接对齐真实 IMU 水平零位，消除固定编码器零点误差与车体坡度静差；
     *       运行期按电机转速自适应展宽低通时间常数，抑制快速机动时 200 Hz IMU 延迟 (~10-15 ms) 造成的瞬态重影超调。
     */
    class VisionPitchHorizonEstimator
    {
    public:
        void Reset()
        {
            initialized_       = false;
            epoch_             = 0U;
            horizon_motor_deg_ = 0.0F;
        }

        float Update(bool valid, uint32_t angleEpoch, float motorTotalDeg, float motorSpeedDps,
                     float imuPitchDeg, float levelImuDeg, int motorToPitchSign, float motorDegPerImuDeg,
                     float dtS, float baseTauS = 0.12F, float speedDeadbandDps = 15.0F,
                     float speedTauGainSPerDps = 0.0045F)
        {
            if (!valid || motorToPitchSign == 0 || !std::isfinite(motorTotalDeg) ||
                !std::isfinite(motorSpeedDps) || !std::isfinite(imuPitchDeg) ||
                !std::isfinite(levelImuDeg) || !std::isfinite(motorDegPerImuDeg) ||
                motorDegPerImuDeg <= 0.0F || !std::isfinite(dtS) || dtS <= 0.0F)
            {
                Reset();
                return 0.0F;
            }
            const float signedGear     = (motorToPitchSign > 0 ? 1.0F : -1.0F) * motorDegPerImuDeg;
            const float instHorizonDeg = motorTotalDeg - (imuPitchDeg - levelImuDeg) * signedGear;
            if (!initialized_ || epoch_ != angleEpoch)
            {
                horizon_motor_deg_ = instHorizonDeg;
                epoch_             = angleEpoch;
                initialized_       = true;
                return horizon_motor_deg_;
            }
            const float excessSpeedDps = std::fmax(0.0F, std::fabs(motorSpeedDps) - std::fmax(0.0F, speedDeadbandDps));
            const float effectiveTauS  = std::fmax(0.01F, baseTauS) + std::fmax(0.0F, speedTauGainSPerDps) * excessSpeedDps;
            const float alpha          = dtS / (effectiveTauS + dtS);
            horizon_motor_deg_        += alpha * (instHorizonDeg - horizon_motor_deg_);
            return horizon_motor_deg_;
        }

        [[nodiscard]] bool  Ready() const { return initialized_; }
        [[nodiscard]] float HorizonMotorDeg() const { return horizon_motor_deg_; }

    private:
        bool     initialized_{};
        uint32_t epoch_{};
        float    horizon_motor_deg_{};
    };

    inline constexpr float kPitchCountToDeg = 360.0F / 8192.0F;

    // 把单圈角的跳变点放在预设行程外，让两个端点始终位于同一段连续角上。
    constexpr uint16_t DecreasingPitchArcMidpoint(uint16_t folded, uint16_t unfolded)
    {
        const uint32_t travel = (8192U + folded - unfolded) % 8192U;
        return static_cast<uint16_t>((8192U + folded - travel / 2U) % 8192U);
    }

    constexpr int16_t PitchArcRelativeCount(uint16_t midpoint, uint16_t raw)
    {
        const int16_t delta = MotorEncoderDelta(midpoint, raw);
        return delta == 4096 ? -4096 : delta;
    }

    inline float PitchArcReferenceDeg(uint16_t midpoint, uint16_t raw, float totalDeg, float signedCountToDeg)
    {
        const float singleTurnReference = midpoint * signedCountToDeg;
        const float measuredReference = totalDeg - PitchArcRelativeCount(midpoint, raw) * signedCountToDeg;
        return singleTurnReference + 360.0F * std::round((measuredReference - singleTurnReference) / 360.0F);
    }

    inline float PitchArcTargetDeg(uint16_t midpoint, uint16_t target, float referenceDeg, float signedCountToDeg)
    {
        // 对准计数区间中点，避免浮点换算误差让遥测读数跳到相邻计数。
        return referenceDeg + (PitchArcRelativeCount(midpoint, target) + 0.5F) * signedCountToDeg;
    }

    /**
     * @brief 结合折叠轴当前位置（折叠侧/展开侧）与 IMU 俯仰角消除单圈 360° 歧义，解析小 Pitch 预设弧基准角。
     * @note 小 Pitch 展开行程约 320°，原单圈跳变点 (raw=2627) 距展开/折叠端点均仅约 5° IMU。
     *       展开侧使用 totalDeg - imuPitch*gear 还原真实展开零位再吸附整圈；折叠侧直接吸附到最近的 foldedRaw 整圈，
     *       即使展开态低头超过 5° IMU 或折叠端微越界也不会错算一整圈 (±360°)。
     */
    inline float ResolvePitchArcReferenceDeg(uint16_t foldedRaw, uint16_t unfoldedRaw,
                                             uint16_t raw, float totalDeg, float signedCountToDeg,
                                             bool nearFoldedEndpoint, bool nearUnfoldedEndpoint,
                                             bool imuValid, float imuPitchDeg, float levelImuDeg,
                                             int motorToPitchSign, float motorDegPerImuDeg)
    {
        const uint16_t midpoint = DecreasingPitchArcMidpoint(foldedRaw, unfoldedRaw);
        const float singleTurnReference = midpoint * signedCountToDeg;
        const auto snapReferenceForAnchor = [&](float estAnchorDeg, uint16_t anchorRaw)
        {
            const float estReference =
                estAnchorDeg - PitchArcRelativeCount(midpoint, anchorRaw) * signedCountToDeg;
            return singleTurnReference +
                   360.0F * std::round((estReference - singleTurnReference) / 360.0F);
        };

        if (nearUnfoldedEndpoint && imuValid && motorToPitchSign != 0 &&
            std::isfinite(imuPitchDeg) && std::isfinite(levelImuDeg) &&
            std::isfinite(motorDegPerImuDeg) && motorDegPerImuDeg > 0.0F)
        {
            const float signedGear = (motorToPitchSign > 0 ? 1.0F : -1.0F) * motorDegPerImuDeg;
            const float estUnfoldedDeg = totalDeg - (imuPitchDeg - levelImuDeg) * signedGear;
            return snapReferenceForAnchor(estUnfoldedDeg, unfoldedRaw);
        }
        if (nearFoldedEndpoint)
        {
            return snapReferenceForAnchor(totalDeg, foldedRaw);
        }
        return PitchArcReferenceDeg(midpoint, raw, totalDeg, signedCountToDeg);
    }

    class PlatformPitchTarget
    {
    public:
        void Update(FoldCommand command, float pitchDeg, float stick, float rateDps, float dtS,
                    float minTargetDeg = -85.0F, float maxTargetDeg = 85.0F)
        {
            if (command == FoldCommand::Neutral && blocked_)
            {
                blocked_ = false;
                holding_ = false;
                ready_ = false;
            }
            if (command != FoldCommand::Unfold)
                unfoldCompleted_ = false;

            const bool startHold = !blocked_ && !holding_ && !unfoldCompleted_ &&
                                   (command == FoldCommand::Fold || command == FoldCommand::Unfold);
            if (!ready_ || startHold)
            {
                targetDeg_ = pitchDeg;
                ready_ = true;
            }
            if (startHold)
                holding_ = true;
            if (holding_ || blocked_)
                return;

            // 限制手动目标对实测姿态的超前量。大扰动后仅限新增步长，保持原参考角。
            constexpr float maxManualLeadDeg = 5.0F;
            const float next = targetDeg_ + stick * rateDps * dtS;
            targetDeg_ = std::clamp(next, std::min(targetDeg_, pitchDeg - maxManualLeadDeg),
                                    std::max(targetDeg_, pitchDeg + maxManualLeadDeg));
            if (minTargetDeg < maxTargetDeg)
                targetDeg_ = std::clamp(targetDeg_, minTargetDeg, maxTargetDeg);
        }

        void UnfoldCompleted()
        {
            holding_ = false;
            unfoldCompleted_ = true;
        }

        void Invalidate(FoldCommand command)
        {
            if (command == FoldCommand::Neutral)
                blocked_ = false;
            else if (holding_ || command == FoldCommand::Fold || command == FoldCommand::Unfold)
                blocked_ = true;
            ready_ = false;
            holding_ = false;
            unfoldCompleted_ = false;
        }

        void BlockFolding() { blocked_ = true; }
        [[nodiscard]] bool FoldingAllowed() const { return !blocked_; }
        [[nodiscard]] float Error(float pitchDeg) const { return targetDeg_ - pitchDeg; }

    private:
        float targetDeg_{};
        bool ready_{};
        bool holding_{};
        bool unfoldCompleted_{};
        bool blocked_{};
    };
}
