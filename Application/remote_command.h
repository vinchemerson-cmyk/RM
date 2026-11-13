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
        if (remote.switch_left == rc::Left_Switch_e::DOWN && remote.switch_right == rc::Right_Switch_e::UP)
            return chassis::Mode::FollowGimbal;
        return chassis::Mode::NoFollow;
    }

    inline bool ChassisRunRequested(const rc::RC_Data_s& remote, bool outputEnabled,
                                    rc::Left_Switch_e    normalRunSwitch)
    {
        const bool bothDown = remote.switch_left == rc::Left_Switch_e::DOWN &&
                              remote.switch_right == rc::Right_Switch_e::DOWN;
        return outputEnabled && !bothDown &&
               (remote.switch_left == normalRunSwitch ||
                SelectChassisMode(remote, outputEnabled) == chassis::Mode::FollowGimbal);
    }
}
