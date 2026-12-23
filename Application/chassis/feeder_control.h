/** @file feeder_control.h @brief 底盘板拨弹状态机，不跨板回传执行状态。 */
#pragma once

#include <cmath>
#include <cstdint>

#include "RobotCommand.hpp"

namespace feeder
{
    enum class State : std::uint8_t
    {
        Idle,
        Single,
        Continuous,
        Reversing,
        Burst50,
    };

    // ---- 单位换算基准 ----
    // 传动链: 36:1 减速 x 42/17 二级 = 88.94 转子圈/拨盘圈; 拨盘按 8 槽计算。
    // 上电前须实测校准: 命令拨盘走 N 槽, 用反馈的 total_angle 累计转子角除以 N, 覆盖 kRotorDegPerSlot。
    // 若实测确认拨盘为 32 槽, 把 kDialSlots 改为 32.0F 即可让单发行程回到原先的 1000.8°。
    inline constexpr float kDialSlots       = 8.0F;
    inline constexpr float kRotorPerDialRev = 36.0F * 42.0F / 17.0F;                  // 88.94
    inline constexpr float kRotorDegPerSlot = 360.0F * kRotorPerDialRev / kDialSlots; // 约 4002.4
    inline constexpr float kRpmToDegPerSec  = 6.0F;                                   // 1 RPM = 6 转子°/s
    inline constexpr float kSlotRpm         = kRotorDegPerSlot / kRpmToDegPerSec;     // 约 667 RPM/(槽/秒)
    inline constexpr unsigned kBurstSlots = 50U;
    inline constexpr std::uint32_t kBurstTimeoutMs = 8000U;
    static_assert(kDialSlots > 0.0F && kRotorPerDialRev > 0.0F, "Feeder gearing must be positive");

    struct Config
    {
        // 转速统一使用转子 RPM; 角度使用转子度。控制器内部把 RPM 乘 kRpmToDegPerSec 后与反馈比较。
        // 括号内为对应的拨盘槽速/槽数, 仅供机械复核, 不参与计算。
        float         speed_rpm{6670.9F};                    // 连发转速: 6670.9 RPM ≈ 10 槽/秒 (667 RPM ≈ 1 槽/秒)
        float         shot_angle_deg{1.0F * kRotorDegPerSlot}; // 单发推进角 (1 槽)
        float         done_tolerance_deg{50.0F};             // 到位角度容差 (约 0.0125 槽)
        float         done_speed_rpm{33.4F};                 // 到位速度容差 (约 0.05 槽/秒)
        float         stall_speed_rpm{333.5F};               // 堵转判据的速度上限 (约 0.5 槽/秒)
        std::int16_t  stall_current_raw{5000};
        std::uint32_t stall_hold_ms{100U};
        float         reverse_speed_rpm{933.9F};             // 反转退弹速度 (约 1.4 槽/秒)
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
                    trigger != Trigger::Continuous && trigger != Trigger::Burst50 && trigger != Trigger::BurstHold)
                {
                    Reset();
                    return output;
                }

                // RPM -> 转子°/s; 角度已是转子度, 可直接与反馈比较。
                const float speed_dps       = config_.speed_rpm * kRpmToDegPerSec;
                const float done_speed_dps  = config_.done_speed_rpm * kRpmToDegPerSec;
                const float stall_speed_dps = config_.stall_speed_rpm * kRpmToDegPerSec;
                const float reverse_dps     = config_.reverse_speed_rpm * kRpmToDegPerSec;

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

                // 上板必须持续许可。完成、故障或撤销后不接受重复的启动帧。
                const bool burstRequest = trigger == Trigger::Burst50 || trigger == Trigger::BurstHold;
                if (state_ == State::Burst50 && (!burstRequest || now - burst_since_ >= kBurstTimeoutMs))
                {
                    Reset();
                    return output;
                }
                if (trigger == Trigger::Stop || (trigger == Trigger::BurstHold && state_ != State::Burst50))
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
                    if (trigger == Trigger::Burst50 && previous_trigger_ == Trigger::BurstHold &&
                        state_ == State::Idle)
                    {
                        target_angle_ = feedback.angle_deg + kBurstSlots * config_.shot_angle_deg;
                        burst_since_ = now;
                        state_ = State::Burst50;
                        stall_tracking_ = false;
                        fire_armed_ = false;
                    }
                    else if (trigger == Trigger::Continuous)
                    {
                        state_        = State::Continuous;
                        target_speed_ = speed_dps;
                    }
                    else if (trigger == Trigger::Single && previous_trigger_ != Trigger::Single &&
                             state_ != State::Single)
                    {
                        target_angle_   = feedback.angle_deg + config_.shot_angle_deg; //把当前目标角度往前推一个槽位
                        state_          = State::Single;
                        stall_tracking_ = false;
                    }
                }
                previous_trigger_ = trigger;

                if (state_ == State::Burst50)
                {
                    // 累计转子角度按净前进行程计数，最后一槽减速，不反推补偿越界。
                    const float remaining = target_angle_ - feedback.angle_deg;
                    if (remaining <= 0.0F)
                    {
                        Reset();
                        return output;
                    }
                    target_speed_ = speed_dps * std::fmax(0.1F, std::fmin(1.0F, remaining / config_.shot_angle_deg));
                }

                if (state_ == State::Single &&
                    std::fabs(target_angle_ - feedback.angle_deg) <= config_.done_tolerance_deg &&
                    std::fabs(feedback.speed_dps) <= done_speed_dps)
                {
                    state_          = State::Idle;
                    stall_tracking_ = false;
                }

                const bool moving = state_ == State::Continuous || state_ == State::Burst50 ||
                                    (state_ == State::Single &&
                                     std::fabs(target_angle_ - feedback.angle_deg) > config_.done_tolerance_deg);
                const bool stalled = moving &&
                                     std::fabs(feedback.speed_dps) < stall_speed_dps &&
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
                    if (state_ == State::Burst50)
                    {
                        Reset();
                        return output;
                    }
                    stall_tracking_ = false;
                    resume_state_   = state_;
                    reverse_since_  = now;
                    state_          = State::Reversing;
                }

                output.state   = state_;
                output.enabled = state_ == State::Single || state_ == State::Continuous || state_ == State::Burst50 ||
                                 state_ == State::Reversing;
                output.position_mode = state_ == State::Single;
                output.angle_deg     = target_angle_;
                output.speed_dps     = state_ == State::Reversing
                                           ? -reverse_dps
                                           : (state_ == State::Continuous || state_ == State::Burst50)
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
            std::uint32_t burst_since_{};
            bool          epoch_valid_{}, fire_armed_{}, stall_tracking_{};
            Trigger       previous_trigger_{Trigger::Stop};
            State         state_{State::Idle}, resume_state_{State::Idle};
    };
}
