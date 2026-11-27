/** @file remote_command.h @brief 底盘模式与运行请求使用同一套拨杆定义。 */
#pragma once
#include "RobotCommand.hpp"
#include "rc/rc.h"

namespace robot
{
    inline chassis::Mode SelectChassisMode(const rc::RC_Data_s& remote, bool outputEnabled)
    {
        if (!outputEnabled)
            return chassis::Mode::Disabled;
        if (remote.CH9_SWC_e == rc::CH_SW_Status_c::DOWN && remote.CH10_SWD_e == rc::CH_SW_Status_c::UP)
            return chassis::Mode::FollowGimbal;
        return chassis::Mode::NoFollow;
    }

    inline bool ChassisRunRequested(const rc::RC_Data_s& remote, bool outputEnabled,
                                    rc::CH_SW_Status_c normalRunSwitch)
    {
        const bool bothDown = remote.CH9_SWC_e == rc::CH_SW_Status_c::DOWN &&
                              remote.CH10_SWD_e == rc::CH_SW_Status_c::DOWN;
        return outputEnabled && !bothDown &&
               (remote.CH9_SWC_e == normalRunSwitch ||
                SelectChassisMode(remote, outputEnabled) == chassis::Mode::FollowGimbal);
    }
}
