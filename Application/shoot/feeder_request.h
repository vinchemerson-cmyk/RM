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
            if (!allowed || !feedPermitted || (swa != Switch::UP && swa != Switch::DOWN))
            {
                armed_ = false;
                return Trigger::Stop;
            }
            if (swa == Switch::UP)
            {
                armed_ = true;
                return Trigger::Ready;
            }
            return armed_ ? Trigger::Run : Trigger::Stop;
        }

    private:
        bool armed_{};
    };
}
