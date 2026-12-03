/** @file feeder_control.h @brief 底盘板拨弹状态机，不跨板回传执行状态。 */
#pragma once

#include <cmath>
#include <cstdint>

#include "RobotCommand.hpp"

#ifndef FEEDER_HZ
#define FEEDER_HZ (25.00)
#endif

namespace feeder
{
    enum class State : std::uint8_t
    {
        Idle,
        Single,
        Continuous,
        Reversing,
    };

    struct Config
    {
        //拨弹盘弹槽与转子圈数比为1/8*42/17*36 = 11.12
        //以下单位为转子速/角度
        float         speed_dps = FEEDER_HZ * 278;   //{32400.0F}; // 36:1、8槽，25槽/秒对应转子278RPM
        float         single_shot_angle_deg{1000.8}; //todo:感觉不太对 36:1、8槽,17:42，每槽转子
        float         single_done_tolerance_deg{50.0F};
        float         single_done_speed_dps{15000.0F};
        float         stall_speed_dps{2000.0F};
        std::int16_t  stall_current_raw{5000};
        std::uint32_t stall_hold_ms{100U};
        float         reverse_speed_dps = 20 * 278;
        std::uint32_t reverse_duration_ms{100U};
    };

    struct Feedback
    {
        float         speed_dps{};
        float         angle_deg{};
        std::int16_t  current_raw{};
        std::uint32_t angle_epoch{};
    };

    struct Output
    {
        bool  enabled{};
        bool  position_mode{};
        float speed_dps{};
        float angle_deg{};
        State state{State::Idle};
    };

    class Controller
    {
        public:
            explicit Controller(const Config& config = {}) : config_(config)
            {
            }

            void Reset()
            {
                state_            = State::Idle;
                resume_state_     = State::Idle;
                previous_trigger_ = Trigger::Stop;
                fire_armed_       = false;
                stall_tracking_   = false;
                target_angle_     = 0.0F;
                target_speed_     = 0.0F;
                epoch_valid_      = false;
            }

            Output Update(Trigger       trigger, bool allowed, const Feedback& feedback,
                          std::uint32_t now, float    dt_s)
            {
                Output output{};
                if (!allowed || !std::isfinite(dt_s) || dt_s <= 0.0F || dt_s > 0.1F ||
                    !std::isfinite(feedback.speed_dps) || !std::isfinite(feedback.angle_deg))
                {
                    Reset();
                    return output;
                }

                //todo:高度防御代码
                if (trigger != Trigger::Stop && trigger != Trigger::Single &&
                    trigger != Trigger::Continuous)
                {
                    Reset();
                    return output;
                }

                if (!epoch_valid_)
                {
                    epoch_       = feedback.angle_epoch;
                    epoch_valid_ = true;
                }
                else if (epoch_ != feedback.angle_epoch)
                {
                    Reset();
                    epoch_       = feedback.angle_epoch;
                    epoch_valid_ = true;
                    return output;
                }

                if (trigger == Trigger::Stop)
                {
                    fire_armed_ = true;
                    if (state_ != State::Single)
                    {
                        state_          = State::Idle;
                        stall_tracking_ = false;
                    }
                }

                if (state_ == State::Reversing && now - reverse_since_ >= config_.reverse_duration_ms)
                {
                    state_          = resume_state_;
                    stall_tracking_ = false;
                }

                if (state_ != State::Reversing && fire_armed_)
                {
                    if (trigger == Trigger::Continuous)
                    {
                        state_        = State::Continuous;
                        target_speed_ = config_.speed_dps;
                    }
                    else if (trigger == Trigger::Single && previous_trigger_ != Trigger::Single &&
                             state_ != State::Single)
                    {
                        target_angle_   = feedback.angle_deg + config_.single_shot_angle_deg; //把当前目标角度往前推一个槽位
                        state_          = State::Single;
                        stall_tracking_ = false;
                    }
                }
                previous_trigger_ = trigger;

                if (state_ == State::Single &&
                    std::fabs(target_angle_ - feedback.angle_deg) <= config_.single_done_tolerance_deg &&
                    std::fabs(feedback.speed_dps) <= config_.single_done_speed_dps)
                {
                    state_          = State::Idle;
                    stall_tracking_ = false;
                }

                const bool moving = state_ == State::Continuous ||
                                    (state_ == State::Single &&
                                     std::fabs(target_angle_ - feedback.angle_deg) > config_.single_done_tolerance_deg);
                const bool stalled = moving &&
                                     std::fabs(feedback.speed_dps) < config_.stall_speed_dps &&
                                     std::abs(static_cast<std::int32_t>(feedback.current_raw)) >= config_.
                                     stall_current_raw;
                if (!stalled)
                    stall_tracking_ = false;
                else if (!stall_tracking_)
                {
                    stall_tracking_ = true;
                    stall_since_    = now;
                }
                if (stalled && now - stall_since_ >= config_.stall_hold_ms)
                {
                    stall_tracking_ = false;
                    resume_state_   = state_;
                    reverse_since_  = now;
                    state_          = State::Reversing;
                }

                output.state   = state_;
                output.enabled = state_ == State::Single || state_ == State::Continuous ||
                                 state_ == State::Reversing;
                output.position_mode = state_ == State::Single;
                output.angle_deg     = target_angle_;
                output.speed_dps     = state_ == State::Reversing
                                           ? -config_.reverse_speed_dps
                                           : state_ == State::Continuous
                                           ? target_speed_
                                           : 0.0F;
                return output;
            }

        private:
            Config        config_{};
            float         target_angle_{};
            float         target_speed_{};
            std::uint32_t epoch_{};
            std::uint32_t stall_since_{}, reverse_since_{};
            bool          epoch_valid_{}, fire_armed_{}, stall_tracking_{};
            Trigger       previous_trigger_{Trigger::Stop};
            State         state_{State::Idle}, resume_state_{State::Idle};
    };
}
