/** @file remote_command.h @brief 底盘模式与运行请求使用同一套拨杆定义。 */
#pragma once
#include "RobotCommand.hpp"
#include "rc/rc.h"

namespace robot
{
    inline chassis::Mode SelectChassisMode(const rc::RC_Data_s& remote, bool outputEnabled)
    {
        using Switch = rc::CH_SW_Status_c;
        if (!outputEnabled || remote.CH10_SWD_e == Switch::DOWN)
            return chassis::Mode::Disabled;
        switch (remote.CH9_SWC_e)
        {
            case Switch::UP: return chassis::Mode::GimbalFrame;
            case Switch::MIDDLE: return chassis::Mode::WorldFrame;
            case Switch::DOWN: return chassis::Mode::Spin;
            default: return chassis::Mode::Disabled;
        }
    }
}
