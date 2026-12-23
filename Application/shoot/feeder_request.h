#pragma once
#include "RobotCommand.hpp"
#include "algorithm/angle_math.h"
#include "rc/rc.h"

namespace shoot
{
    class FeederRequest
    {
    public:
        feeder::Trigger Update(bool allowed, bool ready, bool vrbActive, rc::CH_SW_Status_c swa,
                               uint32_t now, uint32_t frequency)
        {
            using feeder::Trigger;
            const bool changed = armed_ && swa != previous_;
            previous_ = swa;
            armed_ = allowed && ready && !vrbActive;
            if (!armed_)
            {
                pulse_ = false;
                // 保留 VRB 原有手动连发入口，转动期间不缓存 SWA 事件。
                return allowed && vrbActive ? Trigger::Continuous : Trigger::Stop;
            }
            if (changed)
            {
                start_ = now;
                pulse_ = true;
            }
            // 重发窗口只用于容忍丢帧，拨弹行程由下板编码器决定。
            pulse_ = pulse_ && angleMath::Fresh(now, start_, 50U, frequency);
            return pulse_ ? Trigger::Burst50 : Trigger::BurstHold;
        }

    private:
        rc::CH_SW_Status_c previous_{};
        bool armed_{}, pulse_{};
        uint32_t start_{};
    };
}
