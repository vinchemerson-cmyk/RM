/** @file feeder_control.h @brief 底盘板拨弹状态机，不跨板回传执行状态。 */
#pragma once

#include <cmath>
#include <cstdint>

#include "RobotCommand.hpp"
#include "algorithm/PID/pid.h"

namespace feeder
{
    enum class State : std::uint8_t
    {
        Idle,
        Single,
        Reversing = 3, // 保留原有状态编号，2 为已停用的持续连发。
        Continuous,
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
    // 转子 °/s -> 电流指令码。C610 满量程 ±10000 对应 ±10 A；约 667 RPM 速度误差即可输出满电流破除压弹静摩擦。
    inline constexpr PID_Init_Config_s kSpeedPid{
        .kp = 2.5F, .ki = 5.0F, .kd = 0.0F,
        .output_min = -10000.0F, .output_max = 10000.0F,
        .integral_min = -4000.0F, .integral_max = 4000.0F,
    };
    static_assert(kDialSlots > 0.0F && kRotorPerDialRev > 0.0F, "Feeder gearing must be positive");

    struct Config
    {
        // 转速统一使用转子 RPM; 角度使用转子度。控制器内部把 RPM 乘 kRpmToDegPerSec 后与反馈比较。
        // 括号内为对应的拨盘槽速/槽数, 仅供机械复核, 不参与计算。
        float         speed_rpm{14000.8F};                    // 连发转速: 6670.9 RPM ≈ 10 槽/秒 (667 RPM ≈ 1 槽/秒)
        float         shot_angle_deg{1.0F * kRotorDegPerSlot}; // 单发推进角 (1 槽)
        float         done_tolerance_deg{50.0F};             // 到位角度容差 (约 0.0125 槽)
        float         done_speed_rpm{33.4F};                 // 到位速度容差 (约 0.05 槽/秒)
        float         stall_speed_rpm{333.5F};               // 堵转判据的速度上限 (约 0.5 槽/秒)
        std::int16_t  stall_current_raw{7500};               // 7.5 A 以上低速才计入堵转，避开正常压弹启动阻力
        std::uint32_t stall_hold_ms{180U};                   // 持续堵转判定时长
        float         reverse_speed_rpm{10000.9F};             // 反转退弹速度 (约 1.4 槽/秒)
        std::uint32_t reverse_duration_ms{100U};
        std::uint8_t  max_stall_retries{2U};                 // 连发卡弹自动退弹重试上限；超限后停机待 SWA 回 UP
        float         ramp_s{0.15F};                         // 从静止到巡航的最短时间。
        float         single_speed_rpm{3335.0F};             // 单发巡航转速: 转子半速, 约 5 槽/秒。
        float         single_approach_s{0.06F};              // 单发末段位置误差转速度的时间常数。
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
                ready_armed_      = false;
                stall_tracking_   = false;
                stall_retries_    = 0U;
                target_angle_     = 0.0F;
                target_speed_     = 0.0F;
                epoch_valid_      = false;
            }

            Output Update(Trigger       trigger, bool allowed, const Feedback& feedback,
                          std::uint32_t now, float    dt_s)
            {
                Output output{};
                if (!allowed || !std::isfinite(dt_s) || dt_s <= 0.0F || dt_s > 0.1F ||
                    !std::isfinite(feedback.speed_dps) || !std::isfinite(feedback.angle_deg) ||
                    !(config_.single_speed_rpm > 0.0F) || !(config_.single_approach_s > 0.0F))
                {
                    Reset();
                    return output;
                }

                // 旧版连发及未知指令均撤销输出，禁止沿用之前的目标。
                if (trigger != Trigger::Stop && trigger != Trigger::Single &&
                    trigger != Trigger::Run && trigger != Trigger::Ready)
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
                if (trigger == Trigger::Ready)
                {
                    Reset();
                    ready_armed_      = true;
                    previous_trigger_ = Trigger::Ready;
                    return output;
                }
                if (state_ == State::Reversing && resume_state_ == State::Continuous && trigger != Trigger::Run)
                {
                    Reset();
                    return output;
                }
                if (state_ == State::Reversing && now - reverse_since_ >= config_.reverse_duration_ms)
                {
                    state_          = resume_state_;
                    stall_tracking_ = false;
                }
                if (trigger == Trigger::Run)
                {
                    if (state_ == State::Idle)
                    {
                        if (!ready_armed_ || !(config_.ramp_s > 0.0F) || !std::isfinite(speed_dps) || speed_dps <= 0.0F)
                        {
                            Reset();
                            return output;
                        }
                        state_         = State::Continuous;
                        ready_armed_   = false;
                        stall_retries_ = 0U;
                        target_speed_  = 0.0F;
                    }
                    else if (state_ != State::Continuous &&
                             !(state_ == State::Reversing && resume_state_ == State::Continuous))
                    {
                        Reset();
                        return output;
                    }
                    if (state_ == State::Continuous)
                    {
                        target_speed_ = std::fmin(speed_dps, target_speed_ + speed_dps * dt_s / config_.ramp_s);
                        if (std::fabs(feedback.speed_dps) >= 2.0F * stall_speed_dps)
                            stall_retries_ = 0U;
                    }
                }
                else if (state_ == State::Continuous)
                {
                    Reset();
                    return output;
                }
                else if (trigger == Trigger::Stop)
                {
                    ready_armed_ = false;
                    fire_armed_  = true;
                    if (state_ != State::Single)
                    {
                        state_          = State::Idle;
                        stall_tracking_ = false;
                    }
                }
                else if (state_ == State::Idle && fire_armed_ && previous_trigger_ != Trigger::Single)
                {
                    target_angle_   = feedback.angle_deg + config_.shot_angle_deg;
                    state_          = State::Single;
                    stall_tracking_ = false;
                }
                previous_trigger_ = trigger;

                if (state_ == State::Single)
                {
                    // 固定巡航速度推进一槽，末段按剩余角线性收敛，避免位置环增益过低导致爬行。
                    const float remaining = target_angle_ - feedback.angle_deg;
                    target_speed_ = std::fmin(config_.single_speed_rpm * kRpmToDegPerSec,
                                              std::fmax(0.0F, remaining / config_.single_approach_s));
                }

                if (state_ == State::Single &&
                    target_angle_ - feedback.angle_deg <= config_.done_tolerance_deg &&
                    std::fabs(feedback.speed_dps) <= done_speed_dps)
                {
                    state_          = State::Idle;
                    target_speed_   = 0.0F;
                    stall_tracking_ = false;
                }

                const bool moving = state_ == State::Continuous ||
                                    (state_ == State::Single && target_speed_ > stall_speed_dps);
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
                    if (state_ == State::Continuous)
                    {
                        if (stall_retries_ >= config_.max_stall_retries)
                        {
                            Reset();
                            return output;
                        }
                        ++stall_retries_;
                        target_speed_ = 0.0F;
                    }
                    stall_tracking_ = false;
                    resume_state_   = state_;
                    reverse_since_  = now;
                    state_          = State::Reversing;
                }

                output.state   = state_;
                output.enabled = state_ == State::Single || state_ == State::Continuous ||
                                 state_ == State::Reversing;
                output.position_mode = false;
                output.angle_deg     = target_angle_;
                output.speed_dps     = state_ == State::Reversing
                                           ? -reverse_dps
                                           : (state_ == State::Continuous || state_ == State::Single)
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
            std::uint8_t  stall_retries_{};
            bool          epoch_valid_{}, fire_armed_{}, ready_armed_{}, stall_tracking_{};
            Trigger       previous_trigger_{Trigger::Stop};
            State         state_{State::Idle}, resume_state_{State::Idle};
    };
}
