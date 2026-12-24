#pragma once
#include "RobotCommand.hpp"
#include "rc/rc.h"

namespace shoot
{
    class FeederRequest
    {
    public:
        /**
         * @brief 手动模式：SWA 开火，CH6 选择单发/连发。
         * @param singleShot true=单发（每次 SWA 下压只出一发），false=连发。
         */
        feeder::Trigger Update(bool allowed, bool feedPermitted, rc::CH_SW_Status_c swa, bool singleShot)
        {
            using feeder::Trigger;
            using Switch = rc::CH_SW_Status_c;
            visionArmed_ = false;
            if (!allowed || !feedPermitted)
            {
                armed_       = false;
                running_     = false;
                singleFired_ = false;
                return Trigger::Stop;
            }
            if (swa == Switch::UP)
            {
                armed_       = true;
                running_     = false;
                singleFired_ = false;
                // 单发模式用 Stop 预置底盘 fire_armed_，同时保持停机；连发模式用 Ready 武装。
                return singleShot ? Trigger::Stop : Trigger::Ready;
            }
            if (swa == Switch::DOWN)
            {
                if (!armed_)
                    return Trigger::Stop;
                if (singleShot)
                {
                    singleFired_ = true; // 同一次下压只触发一发，松开 SWA 后才允许下一发。
                    return Trigger::Single;
                }
                running_ = true;
                return Trigger::Run;
            }
            if (swa == Switch::MIDDLE)
            {
                // 二档开关拨动途中采样落入中间阈值带时保持当前状态，避免误清武装或打断启动斜坡。
                if (!armed_)
                    return Trigger::Stop;
                if (singleShot)
                    return singleFired_ ? Trigger::Single : Trigger::Stop;
                return running_ ? Trigger::Run : Trigger::Ready;
            }
            armed_       = false;
            running_     = false;
            singleFired_ = false;
            return Trigger::Stop;
        }

        /**
         * @brief 自瞄模式下由视觉 0x10 帧的 fire_flag 驱动拨弹盘。
         * @note 首次先发 Ready 完成底盘武装；fire 撤销或链路失效时发 Stop/Ready，底盘立即停机。
         */
        feeder::Trigger UpdateVision(bool allowed, bool feedPermitted, bool fire)
        {
            using feeder::Trigger;
            armed_   = false;
            running_ = false;
            if (!allowed || !feedPermitted)
            {
                visionArmed_ = false;
                return Trigger::Stop;
            }
            if (fire && visionArmed_)
                return Trigger::Run;
            visionArmed_ = true;
            return Trigger::Ready;
        }

    private:
        bool armed_{};
        bool running_{};
        bool visionArmed_{};
        bool singleFired_{};
    };
}
