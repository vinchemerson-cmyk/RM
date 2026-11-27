#pragma once

#include <algorithm>
#include <cmath>

namespace gimbal
{
    enum class FoldCommand { Disabled, Neutral, Fold, Unfold };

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
