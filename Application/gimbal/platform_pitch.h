#pragma once

#include <algorithm>
#include <cmath>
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

    // 假设平台水平时质心与转轴的连线水平。姿态无效时仅保留原位置环。
    inline float PitchGravityNm(float horizontalNm, float levelDeg, bool fresh, float pitchDeg)
    {
        const float relativeDeg = pitchDeg - levelDeg;
        if (!fresh || horizontalNm == 0.0F || !std::isfinite(horizontalNm) ||
            !std::isfinite(relativeDeg) || std::fabs(relativeDeg) >= 85.0F)
            return 0.0F;
        return horizontalNm * std::cos(relativeDeg * 0.01745329252F);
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
        float hard_margin_deg{5.0F};
    };

    /**
     * @brief 展开态到位后锁存 0° 基准，并在展开手控期间提供 ±30° 软限位与保护区限位。
     * @note 预设折叠/展开需跨越约 320° 单圈行程，因此仅在 Unfold 到位后启用展开限位。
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

        [[nodiscard]] MotorAngleLimits TargetLimits(const MotorAngleLimits& fallback,
                                                      const UnfoldedAngleLimitConfig& cfg) const
        {
            if (!active_ || !cfg.enabled)
                return fallback;
            return MotorAngleLimits{
                .calibrated = true,
                .continuous = false,
                .zero_raw   = zero_raw_,
                .min_deg    = cfg.min_deg,
                .max_deg    = cfg.max_deg,
            };
        }

        [[nodiscard]] MotorAngleLimits GuardLimits(const MotorAngleLimits& fallback,
                                                     const UnfoldedAngleLimitConfig& cfg) const
        {
            if (!active_ || !cfg.enabled)
                return fallback;
            const float margin = std::max(0.0F, cfg.hard_margin_deg);
            return MotorAngleLimits{
                .calibrated = true,
                .continuous = false,
                .zero_raw   = zero_raw_,
                .min_deg    = cfg.min_deg - margin,
                .max_deg    = cfg.max_deg + margin,
            };
        }

    private:
        bool     active_{};
        bool     frozen_{};
        uint16_t zero_raw_{};
        uint32_t zero_epoch_{};
        float    zero_total_deg_{};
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

    class PlatformPitchTarget
    {
    public:
        void Update(FoldCommand command, float pitchDeg, float stick, float rateDps, float dtS)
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
