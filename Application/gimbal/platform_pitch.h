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
        [[nodiscard]] bool ManualAim() const { return phase_ == Phase::Manual; }

    private:
        enum class Phase { Moving, Leveling, Ready, Manual };
        FoldCommand command_{FoldCommand::Disabled};
        Phase phase_{Phase::Moving};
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
