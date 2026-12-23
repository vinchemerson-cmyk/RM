#pragma once
#include "RobotCommand.hpp"
#include "rc/rc.h"

namespace shoot
{
    class FeederRequest
    {
    public:
        feeder::Trigger Update(bool allowed, bool feedPermitted, rc::CH_SW_Status_c swa)
        {
            using feeder::Trigger;
            using Switch = rc::CH_SW_Status_c;
            if (!allowed || !feedPermitted)
            {
                armed_   = false;
                running_ = false;
                return Trigger::Stop;
            }
            if (swa == Switch::UP)
            {
                armed_   = true;
                running_ = false;
                return Trigger::Ready;
            }
            if (swa == Switch::DOWN)
            {
                if (!armed_)
                    return Trigger::Stop;
                running_ = true;
                return Trigger::Run;
            }
            if (swa == Switch::MIDDLE)
            {
                // 二档开关拨动途中采样落入中间阈值带时保持当前状态，避免误清武装或打断启动斜坡。
                if (!armed_)
                    return Trigger::Stop;
                return running_ ? Trigger::Run : Trigger::Ready;
            }
            armed_   = false;
            running_ = false;
            return Trigger::Stop;
        }

    private:
        bool armed_{};
        bool running_{};
    };
}
