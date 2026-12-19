/**
 * @file YawSineSysId.hpp
 * @brief Yaw 轴在线物理辨识、阶跃验证与旋转装甲板（正弦期望轨迹）跟踪特调状态机；
 *        无 HAL/RTOS 依赖，支持宿主机仿真测试与 EmberProbe 实时调参录波。
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "algorithm/LADRC/ladrc.h"
#include "algorithm/LQI/lqi_controller.h"
#include "AimPitchSysId.hpp"
#include "SineTracking.hpp"

namespace gimbal::yaw_sysid
{
    inline constexpr std::uint32_t kTraceCapacity = 3100U;

    enum class Mode : std::uint32_t
    {
        Off       = 0U,
        MultiSine = 1U, ///< 力矩扫频激励，用于辨识 Yaw 转动惯量 (1/b0) 与摩擦。
        StepTest  = 2U, ///< 阶跃响应对照。
        SineTrack = 3U, ///< 正弦期望位置跟踪（支持连续 1kHz 与模拟 0x10 100Hz 速度前馈插值）。
    };

    enum class Phase : std::uint32_t
    {
        Idle    = 0U,
        Running = 1U,
        Done    = 2U,
        Aborted = 3U,
    };

    enum class AbortReason : std::uint32_t
    {
        None      = 0U,
        Safety    = 1U,
        Stick     = 2U,
        Feedback  = 3U,
        Travel    = 4U,
        Overspeed = 5U,
        Config    = 6U,
    };

    struct Sample
    {
        std::uint32_t time_ms{};
        float         target_deg{};
        float         target_vel_dps{};
        float         angle_deg{};
        float         speed_dps{};
        float         torque_cmd_nm{};
        float         torque_fb_nm{};
        float         z1_deg{};
        float         z2_dps{};
        float         z3_dps2{};
    };

    /**
     * @brief 上位机通过 EmberProbe 在线改写的 Yaw 辨识与正弦特调配置。
     */
    struct Config
    {
        std::uint32_t request_seq{0U};        ///< 递增该值以当前 mode 启动一次新实验。
        std::uint32_t mode{0U};               ///< 0=关闭, 1=MultiSine辨识, 2=StepTest, 3=SineTrack。
        std::uint32_t use_ladrc{1U};          ///< 0=Yaw LQI+前馈, 1=Yaw LADRC+前馈（实车正弦特调默认 LADRC）。
        std::uint32_t apply_ladrc_config{0U}; ///< 递增该值热更新 Yaw LADRC 参数。

        float omega_c_rad_s{22.0F};
        float omega_o_rad_s{54.0F};
        float b0{640.0F};
        float disturbance_limit{6000.0F};
        float td_max_speed_dps{600.0F};
        float td_max_accel_dps2{2500.0F};
        float mit_kd{0.25F};                  ///< 电机端 20 kHz 误差阻尼 N·m/(rad/s)。

        float max_travel_deg{35.0F};
        float max_speed_dps{450.0F};

        float         exc_amplitude_nm{0.80F};
        std::uint32_t exc_duration_ms{2500U};
        float         exc_stab_kp{0.25F};
        float         exc_stab_kd{0.010F};

        float         step_deg{10.0F};
        std::uint32_t step_hold_ms{1000U};

        // 正弦期望位置跟踪特调参数（典型小陀螺：±5~15° @ 0.5~2.5 Hz）。
        float         sine_amp_deg{10.0F};
        float         sine_freq_hz{1.5F};
        std::uint32_t sine_duration_ms{3000U};
        std::uint32_t sine_use_feedforward{1U};      ///< 1=速度/加速度/摩擦前馈, 0=纯位置闭环对照。
        std::uint32_t sine_simulate_100hz{0U};       ///< 1=模拟自瞄 0x10 100Hz (Yaw, YawSpeed) 下发+插值。
        float         sine_inertia_nm_per_dps2{0.00156F};///< LQI 惯量前馈 J (N·m/(°/s²))，对应实测 b0≈640。
        float         sine_viscous_nm_per_dps{0.0040F};  ///< 粘滞摩擦速度前馈 (N·m/(°/s))。
        float         sine_coulomb_nm{0.06F};            ///< 库仑静摩擦前馈 (N·m)。
        float         sine_accel_scale{1.0F};        ///< 加速度前馈缩放倍率。
    };

    struct Status
    {
        std::uint32_t active_seq{};
        std::uint32_t active_mode{};
        std::uint32_t phase{};
        std::uint32_t abort_reason{};
        std::uint32_t sample_count{};
        float         origin_deg{};
        float         max_abs_travel_deg{};
        float         max_abs_speed_dps{};
        std::uint32_t ladrc_configured{};
        float         sine_rms_err_deg{};
        float         sine_max_err_deg{};
        float         sine_gain_ratio{};
        float         sine_phase_lag_deg{};
        float         sine_phase_lag_ms{};
    };

    struct StepResult
    {
        bool  active{};
        bool  just_finished{};
        float target_deg{};
        float target_vel_dps{};
        float torque_nm{};
        float mit_kd{};
    };

    class Harness
    {
    public:
        bool SyncLadrcConfig(const Config& cfg, float sample_period_s, float torque_limit_nm, LADRCInstance& ladrc)
        {
            if (!ladrc_initialized_ || cfg.apply_ladrc_config != last_ladrc_seq_)
            {
                ladrc_initialized_ = true;
                last_ladrc_seq_    = cfg.apply_ladrc_config;
                const LADRC_Init_Config_s init{
                    .omega_o_rad_s     = cfg.omega_o_rad_s,
                    .omega_c_rad_s     = cfg.omega_c_rad_s,
                    .b0                = cfg.b0,
                    .sample_period_s   = sample_period_s,
                    .output_min        = -torque_limit_nm,
                    .output_max        = torque_limit_nm,
                    .disturbance_limit = cfg.disturbance_limit,
                    .td_max_speed      = cfg.td_max_speed_dps,
                    .td_max_accel      = cfg.td_max_accel_dps2,
                };
                (void)ladrc.Configure(init);
                status_.ladrc_configured = ladrc.IsConfigured() ? 1U : 0U;
            }
            return ladrc.IsConfigured();
        }

        StepResult Step(const Config&  cfg,
                        bool           allowed,
                        bool           feedback_valid,
                        float          stick,
                        float          angle_deg,
                        float          speed_dps,
                        float          torque_fb_nm,
                        std::uint32_t  now_ms,
                        float          dt_s,
                        float          torque_limit_nm,
                        LQIController& lqi,
                        LADRCInstance& ladrc,
                        Sample*        trace_buf,
                        std::uint32_t  trace_capacity)
        {
            StepResult result{};
            (void)SyncLadrcConfig(cfg, dt_s > 0.0F ? dt_s : 0.001F, torque_limit_nm, ladrc);

            if (cfg.request_seq != last_request_seq_)
            {
                last_request_seq_ = cfg.request_seq;
                if (cfg.mode == static_cast<std::uint32_t>(Mode::MultiSine) ||
                    cfg.mode == static_cast<std::uint32_t>(Mode::StepTest) ||
                    cfg.mode == static_cast<std::uint32_t>(Mode::SineTrack))
                {
                    BeginRun(cfg, allowed, feedback_valid, stick, angle_deg, speed_dps,
                             now_ms, torque_limit_nm, lqi, ladrc);
                }
                else
                {
                    status_.phase        = static_cast<std::uint32_t>(Phase::Idle);
                    status_.abort_reason = static_cast<std::uint32_t>(AbortReason::None);
                }
            }

            if (status_.phase != static_cast<std::uint32_t>(Phase::Running))
                return result;

            if (!allowed)
                return Abort(AbortReason::Safety, lqi, ladrc);
            if (std::fabs(stick) > 0.05F)
                return Abort(AbortReason::Stick, lqi, ladrc);
            if (!feedback_valid || !std::isfinite(angle_deg) || !std::isfinite(speed_dps))
                return Abort(AbortReason::Feedback, lqi, ladrc);

            const float travel = std::fabs(angle_deg - status_.origin_deg);
            const float absSpd = std::fabs(speed_dps);
            status_.max_abs_travel_deg = std::max(status_.max_abs_travel_deg, travel);
            status_.max_abs_speed_dps  = std::max(status_.max_abs_speed_dps, absSpd);

            const float maxTravel = std::clamp(cfg.max_travel_deg, 2.0F, 90.0F);
            const float maxSpeed  = std::clamp(cfg.max_speed_dps, 30.0F, 800.0F);
            if (travel > maxTravel)
                return Abort(AbortReason::Travel, lqi, ladrc);
            if (absSpd > maxSpeed)
                return Abort(AbortReason::Overspeed, lqi, ladrc);

            const std::uint32_t elapsed_ms = now_ms - start_ms_;
            float               targetDeg    = status_.origin_deg;
            float               targetVelDps = 0.0F;
            float               torqueNm     = 0.0F;
            float               mitKd        = 0.0F;
            bool                finished     = false;

            if (active_mode_ == Mode::MultiSine)
            {
                constexpr std::uint32_t kBaseMs = 200U;
                const std::uint32_t     durMs   = std::clamp<std::uint32_t>(cfg.exc_duration_ms, 500U, kTraceCapacity);
                if (elapsed_ms >= durMs)
                {
                    finished = true;
                }
                else
                {
                    targetDeg       = status_.origin_deg;
                    const float kp  = std::clamp(cfg.exc_stab_kp, 0.05F, 1.0F);
                    const float kd  = std::clamp(cfg.exc_stab_kd, 0.001F, 0.05F);
                    const float amp = std::clamp(cfg.exc_amplitude_nm, 0.0F, std::min(3.0F, torque_limit_nm));
                    float       exc = 0.0F;
                    if (elapsed_ms >= kBaseMs)
                    {
                        const float excElapsedS = static_cast<float>(elapsed_ms - kBaseMs) * 0.001F;
                        const float excTotalS   = static_cast<float>(durMs - kBaseMs) * 0.001F;
                        exc = amp * gimbal::sysid::MultiSineWaveform(excElapsedS, excTotalS);
                    }
                    torqueNm = kp * (targetDeg - angle_deg) - kd * speed_dps + exc;
                    torqueNm = std::clamp(torqueNm, -torque_limit_nm, torque_limit_nm);
                }
            }
            else if (active_mode_ == Mode::StepTest)
            {
                constexpr std::uint32_t kBaseMs = 300U;
                const std::uint32_t     holdMs  = std::clamp<std::uint32_t>(cfg.step_hold_ms, 200U, 1350U);
                const std::uint32_t     totalMs = std::min(kBaseMs + 2U * holdMs, kTraceCapacity);
                const float             step    = std::clamp(cfg.step_deg, -maxTravel * 0.8F, maxTravel * 0.8F);
                if (elapsed_ms >= totalMs)
                {
                    finished = true;
                }
                else
                {
                    targetDeg = status_.origin_deg +
                                ((elapsed_ms >= kBaseMs && elapsed_ms < kBaseMs + holdMs) ? step : 0.0F);
                    mitKd = std::clamp(cfg.mit_kd, 0.0F, 2.0F);
                    if (cfg.use_ladrc != 0U)
                    {
                        if (!ladrc.IsConfigured())
                            return Abort(AbortReason::Config, lqi, ladrc);
                        torqueNm     = ladrc.Update(targetDeg, angle_deg, dt_s);
                        targetVelDps = ladrc.TrackingVelocity();
                    }
                    else
                    {
                        if (!lqi.IsConfigured())
                            return Abort(AbortReason::Config, lqi, ladrc);
                        torqueNm = lqi.Update(targetDeg, angle_deg, speed_dps, dt_s);
                    }
                }
            }
            else if (active_mode_ == Mode::SineTrack)
            {
                constexpr float     kRampSec = 0.25F;
                const std::uint32_t durMs    = std::clamp<std::uint32_t>(cfg.sine_duration_ms, 800U, kTraceCapacity);
                const float         freqHz   = std::clamp(cfg.sine_freq_hz, 0.2F, 5.0F);
                const float         ampDeg   = std::clamp(std::fabs(cfg.sine_amp_deg), 1.0F, maxTravel * 0.85F);

                if (elapsed_ms >= durMs)
                {
                    const auto metrics         = sine_metrics_.Compute();
                    status_.sine_rms_err_deg   = metrics.rms_err_deg;
                    status_.sine_max_err_deg   = metrics.max_err_deg;
                    status_.sine_gain_ratio    = metrics.gain_ratio;
                    status_.sine_phase_lag_deg = metrics.phase_lag_deg;
                    status_.sine_phase_lag_ms  = metrics.phase_lag_ms;
                    finished                   = true;
                }
                else
                {
                    const float elapsedS = static_cast<float>(elapsed_ms) * 0.001F;
                    const auto  exactRef = gimbal::sine::EvaluateSineReference(elapsedS, ampDeg, freqHz, kRampSec);
                    gimbal::sine::TrajectoryPoint ctrlRef = exactRef;

                    if (cfg.sine_simulate_100hz != 0U)
                    {
                        if (!sine_interp_.Initialized() || elapsed_ms >= next_vision_pkt_ms_)
                        {
                            const float pktDtS = sine_interp_.Initialized()
                                                     ? static_cast<float>(elapsed_ms - last_vision_pkt_ms_) * 0.001F
                                                     : 0.01F;
                            sine_interp_.PushPacket(exactRef.pos_deg, exactRef.vel_dps, pktDtS);
                            last_vision_pkt_ms_ = elapsed_ms;
                            next_vision_pkt_ms_ = ((elapsed_ms / 10U) + 1U) * 10U;
                        }
                        ctrlRef = sine_interp_.Sample(dt_s, false);
                    }

                    targetDeg = status_.origin_deg + ctrlRef.pos_deg;
                    mitKd     = std::clamp(cfg.mit_kd, 0.0F, 2.0F);
                    const float fricFfNm = (cfg.sine_use_feedforward != 0U)
                                               ? gimbal::sine::FrictionFeedforwardNm(
                                                     ctrlRef.vel_dps, cfg.sine_coulomb_nm,
                                                     cfg.sine_viscous_nm_per_dps)
                                               : 0.0F;
                    const float accelScale  = std::clamp(cfg.sine_accel_scale, 0.0F, 2.0F);
                    const float scaledAccel = ctrlRef.accel_dps2 * accelScale;

                    if (cfg.use_ladrc != 0U)
                    {
                        if (!ladrc.IsConfigured())
                            return Abort(AbortReason::Config, lqi, ladrc);
                        if (cfg.sine_use_feedforward != 0U)
                        {
                            // 已知摩擦补偿走 gravity/disturbance 通道，避免 ESO 重复补偿。
                            torqueNm = ladrc.UpdateTrajectory(
                                targetDeg, ctrlRef.vel_dps, scaledAccel, angle_deg, dt_s, 0.0F, fricFfNm);
                            targetVelDps = ctrlRef.vel_dps;
                        }
                        else
                        {
                            torqueNm     = ladrc.Update(targetDeg, angle_deg, dt_s);
                            targetVelDps = ladrc.TrackingVelocity();
                        }
                    }
                    else
                    {
                        if (!lqi.IsConfigured())
                            return Abort(AbortReason::Config, lqi, ladrc);
                        float ffNm = 0.0F;
                        if (cfg.sine_use_feedforward != 0U)
                        {
                            const float inertia = (cfg.sine_inertia_nm_per_dps2 > 0.0F)
                                                      ? cfg.sine_inertia_nm_per_dps2
                                                      : ((cfg.b0 > 1.0F) ? (1.0F / cfg.b0) : 0.0F);
                            ffNm = lqi.SpeedGain() * ctrlRef.vel_dps + inertia * scaledAccel + fricFfNm;
                            targetVelDps = ctrlRef.vel_dps;
                        }
                        torqueNm = lqi.Update(targetDeg, angle_deg, speed_dps, dt_s, ffNm);
                    }

                    sine_metrics_.Add(elapsedS, exactRef.pos_deg, angle_deg - status_.origin_deg);
                }
            }

            if (finished)
            {
                status_.phase         = static_cast<std::uint32_t>(Phase::Done);
                status_.abort_reason  = static_cast<std::uint32_t>(AbortReason::None);
                result.active         = false;
                result.just_finished  = true;
                result.target_deg     = angle_deg;
                result.target_vel_dps = 0.0F;
                result.torque_nm      = 0.0F;
                result.mit_kd         = 0.0F;
                return result;
            }

            if (!std::isfinite(torqueNm))
                return Abort(AbortReason::Config, lqi, ladrc);

            if (trace_buf != nullptr && status_.sample_count < trace_capacity)
            {
                const bool hasLadrcState =
                    (active_mode_ == Mode::StepTest || active_mode_ == Mode::SineTrack) &&
                    cfg.use_ladrc != 0U && ladrc.HasEstimate();
                trace_buf[status_.sample_count] = Sample{
                    .time_ms        = elapsed_ms,
                    .target_deg     = targetDeg - status_.origin_deg,
                    .target_vel_dps = targetVelDps,
                    .angle_deg      = angle_deg - status_.origin_deg,
                    .speed_dps      = speed_dps,
                    .torque_cmd_nm  = torqueNm,
                    .torque_fb_nm   = torque_fb_nm,
                    .z1_deg         = hasLadrcState ? (ladrc.EstimatedPosition() - status_.origin_deg) : 0.0F,
                    .z2_dps         = hasLadrcState ? ladrc.EstimatedVelocity() : 0.0F,
                    .z3_dps2        = hasLadrcState ? ladrc.EstimatedDisturbance() : 0.0F,
                };
                ++status_.sample_count;
            }

            result.active         = true;
            result.target_deg     = targetDeg;
            result.target_vel_dps = targetVelDps;
            result.torque_nm      = torqueNm;
            result.mit_kd         = mitKd;
            return result;
        }

        [[nodiscard]] const Status& CurrentStatus() const { return status_; }

    private:
        void BeginRun(const Config&  cfg,
                      bool           allowed,
                      bool           feedback_valid,
                      float          stick,
                      float          angle_deg,
                      float          speed_dps,
                      std::uint32_t  now_ms,
                      float          torque_limit_nm,
                      LQIController& lqi,
                      LADRCInstance& ladrc)
        {
            active_mode_             = static_cast<Mode>(cfg.mode);
            status_                  = {};
            status_.active_seq       = cfg.request_seq;
            status_.active_mode      = cfg.mode;
            status_.origin_deg       = angle_deg;
            status_.ladrc_configured = ladrc.IsConfigured() ? 1U : 0U;
            start_ms_                = now_ms;
            last_vision_pkt_ms_      = 0U;
            next_vision_pkt_ms_      = 0U;
            sine_interp_.Reset();
            const float sineFreq = std::clamp(cfg.sine_freq_hz, 0.2F, 5.0F);
            sine_metrics_.Reset(sineFreq, std::max(0.35F, 0.5F / sineFreq));

            if (!allowed)
            {
                (void)Abort(AbortReason::Safety, lqi, ladrc);
                return;
            }
            if (std::fabs(stick) > 0.05F)
            {
                (void)Abort(AbortReason::Stick, lqi, ladrc);
                return;
            }
            if (!feedback_valid || !std::isfinite(angle_deg) || !std::isfinite(speed_dps))
            {
                (void)Abort(AbortReason::Feedback, lqi, ladrc);
                return;
            }
            if (torque_limit_nm <= 0.0F)
            {
                (void)Abort(AbortReason::Config, lqi, ladrc);
                return;
            }
            const bool needsLadrc = (active_mode_ == Mode::StepTest || active_mode_ == Mode::SineTrack) &&
                                    cfg.use_ladrc != 0U;
            const bool needsLqi   = (active_mode_ == Mode::StepTest || active_mode_ == Mode::SineTrack) &&
                                    cfg.use_ladrc == 0U;
            if ((needsLadrc && !ladrc.IsConfigured()) || (needsLqi && !lqi.IsConfigured()))
            {
                (void)Abort(AbortReason::Config, lqi, ladrc);
                return;
            }

            lqi.Reset();
            ladrc.Reset();
            status_.phase = static_cast<std::uint32_t>(Phase::Running);
        }

        StepResult Abort(AbortReason reason, LQIController& lqi, LADRCInstance& ladrc)
        {
            lqi.Reset();
            ladrc.Reset();
            status_.phase        = static_cast<std::uint32_t>(Phase::Aborted);
            status_.abort_reason = static_cast<std::uint32_t>(reason);
            return StepResult{.active = false, .just_finished = true, .target_deg = 0.0F,
                              .target_vel_dps = 0.0F, .torque_nm = 0.0F, .mit_kd = 0.0F};
        }

        Mode                                   active_mode_{Mode::Off};
        Status                                 status_{};
        std::uint32_t                          last_request_seq_{0U};
        std::uint32_t                          last_ladrc_seq_{0U};
        bool                                   ladrc_initialized_{false};
        std::uint32_t                          start_ms_{0U};
        std::uint32_t                          last_vision_pkt_ms_{0U};
        std::uint32_t                          next_vision_pkt_ms_{0U};
        gimbal::sine::VisionTargetInterpolator sine_interp_{};
        gimbal::sine::MetricAccumulator        sine_metrics_{};
    };
} // namespace gimbal::yaw_sysid
