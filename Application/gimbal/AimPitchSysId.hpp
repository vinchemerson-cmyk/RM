/**
 * @file AimPitchSysId.hpp
 * @brief Aim Pitch 轴在线物理辨识与 LADRC 参数调优状态机；无 HAL/RTOS 依赖，可在宿主机测试。
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include "algorithm/LADRC/ladrc.h"
#include "algorithm/LQI/lqi_controller.h"
#include "SineTracking.hpp"
#include "platform_pitch.h"

namespace gimbal::sysid
{
    inline constexpr std::uint32_t kTraceCapacity = 3100U;
    inline constexpr float         kTwoPi         = 6.28318530717958647692F;

    enum class Mode : std::uint32_t
    {
        Off         = 0U,
        GravityHold = 1U,
        MultiSine   = 2U,
        StepTest    = 3U,
        MultiStep   = 4U,
        SineTrack   = 5U,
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
        Attitude  = 7U,
    };

    struct Sample
    {
        std::uint32_t time_ms{};
        float         target_deg{};
        float         angle_deg{};
        float         speed_dps{};
        float         torque_cmd_nm{};
        float         torque_fb_nm{};
        float         imu_pitch_deg{};
        float         z1_deg{};
        float         z2_dps{};
        float         z3_dps2{};
    };

    /**
     * @brief 上位机通过 EmberProbe 在线改写的配置与触发指令。
     */
    struct Config
    {
        std::uint32_t request_seq{0U};         ///< 递增该值以当前 mode 启动一次新实验。
        std::uint32_t mode{0U};                ///< 0=正常控制, 1=静态重力阶梯, 2=多正弦扫频激励, 3=阶跃对照。
        std::uint32_t use_ladrc{0U};           ///< 0=LQI, 1=LADRC（同时作用于正常手控与 StepTest）。
        std::uint32_t apply_ladrc_config{0U};  ///< 递增该值以热更新 LADRC 带宽与 b0。

        float omega_c_rad_s{18.0F};
        float omega_o_rad_s{54.0F};
        float b0{603.0F};
        float disturbance_limit{6030.0F};
        float td_max_speed_dps{0.0F};
        float td_max_accel_dps2{0.0F};
        float mit_kd{0.0F};

        float gravity_horizontal_nm{-0.33F};
        float gravity_level_deg{0.0F};
        float gravity_sine_nm{0.0F};

        float max_travel_deg{14.0F};
        float max_speed_dps{260.0F};

        float         exc_amplitude_nm{0.45F};
        std::uint32_t exc_duration_ms{2500U};
        float         exc_stab_kp{0.12F};
        float         exc_stab_kd{0.004F};

        float         step_deg{4.0F};
        std::uint32_t step_hold_ms{1000U};
        std::uint32_t multi_step_imu{1U};

        // 正弦期望位置跟踪特调参数（模拟自瞄追踪旋转装甲板，支持 100 Hz 速度前馈插值对照）。
        float         sine_amp_deg{5.0F};              ///< 正弦幅值（sine_in_imu=1 时为 IMU 度，否则电机度）。
        float         sine_freq_hz{1.5F};              ///< 正弦频率（Hz，建议 0.5 ~ 2.5 Hz）。
        std::uint32_t sine_duration_ms{3000U};         ///< 正弦测试总时长（ms，上限 kTraceCapacity）。
        std::uint32_t sine_in_imu{1U};                 ///< 1=幅值按 IMU 俯仰角折算电机角, 0=直接按电机角。
        std::uint32_t sine_use_feedforward{1U};        ///< 1=轨迹速度/加速度前馈(UpdateTrajectory), 0=纯位置(TD)。
        std::uint32_t sine_simulate_100hz{0U};         ///< 1=模拟自瞄 0x10 100Hz (位置+速度) 采样与插值, 0=连续 1kHz。
        float         sine_motor_per_imu{1.0F};        ///< 电机角 / IMU 俯仰角标定传动比（1:1 直驱）。
        float         sine_accel_scale{0.20F};         ///< 加速度前馈倍率（实车 0.5~2.5 Hz 正弦特调最优值）。
        float         sine_coulomb_nm{0.04F};          ///< 库仑摩擦前馈（N·m，抑制正弦波峰换向平顶）。
        float         sine_viscous_nm_per_dps{0.0060F};///< 附加粘滞速度前馈（N·m/(°/s)）。
    };

    struct Status
    {
        std::uint32_t active_seq{};
        std::uint32_t active_mode{};
        std::uint32_t phase{};
        std::uint32_t abort_reason{};
        std::uint32_t sample_count{};
        float         origin_deg{};
        float         origin_imu_pitch_deg{};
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
    };

    inline float MultiSineWaveform(float elapsed_s, float duration_s)
    {
        if (elapsed_s < 0.0F || duration_s <= 0.0F || elapsed_s >= duration_s)
            return 0.0F;

        static constexpr std::array<float, 7> kFreqsHz{1.3F, 2.3F, 3.7F, 5.9F, 8.9F, 13.7F, 19.3F};
        constexpr float                       kM        = 7.0F;
        constexpr float                       kPi       = 3.14159265358979323846F;
        constexpr float                       kNorm     = 4.5F;
        constexpr float                       kFadeSec  = 0.05F;

        float sum = 0.0F;
        for (std::size_t i = 0; i < kFreqsHz.size(); ++i)
        {
            const float m     = static_cast<float>(i);
            const float phase = -kPi * m * (m - 1.0F) / kM;
            sum += std::sin(kTwoPi * kFreqsHz[i] * elapsed_s + phase);
        }

        float window = 1.0F;
        if (elapsed_s < kFadeSec)
            window = 0.5F * (1.0F - std::cos(kPi * elapsed_s / kFadeSec));
        else if (duration_s - elapsed_s < kFadeSec)
            window = 0.5F * (1.0F - std::cos(kPi * (duration_s - elapsed_s) / kFadeSec));

        return std::clamp(sum / kNorm, -1.0F, 1.0F) * window;
    }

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
                            bool           imu_fresh,
                            float          imu_pitch_deg,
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

                // 新请求边沿触发，不在同一 seq 上重复启动。
                if (cfg.request_seq != last_request_seq_)
                {
                    last_request_seq_ = cfg.request_seq;
                    if (cfg.mode == static_cast<std::uint32_t>(Mode::GravityHold) ||
                        cfg.mode == static_cast<std::uint32_t>(Mode::MultiSine) ||
                        cfg.mode == static_cast<std::uint32_t>(Mode::StepTest) ||
                        cfg.mode == static_cast<std::uint32_t>(Mode::MultiStep) ||
                        cfg.mode == static_cast<std::uint32_t>(Mode::SineTrack))
                    {
                        BeginRun(cfg, allowed, feedback_valid, stick, angle_deg, speed_dps,
                                 imu_fresh, imu_pitch_deg, now_ms, torque_limit_nm, lqi, ladrc);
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
                if (std::fabs(stick) > 0.0F)
                    return Abort(AbortReason::Stick, lqi, ladrc);
                if (!feedback_valid || !std::isfinite(angle_deg) || !std::isfinite(speed_dps))
                    return Abort(AbortReason::Feedback, lqi, ladrc);

                const float travel = std::fabs(angle_deg - status_.origin_deg);
                const float absSpd = std::fabs(speed_dps);
                status_.max_abs_travel_deg = std::max(status_.max_abs_travel_deg, travel);
                status_.max_abs_speed_dps  = std::max(status_.max_abs_speed_dps, absSpd);

                const float maxTravelLimit =
                    (active_mode_ == Mode::GravityHold || active_mode_ == Mode::MultiStep)
                        ? 150.0F
                        : (active_mode_ == Mode::SineTrack ? 90.0F : 18.0F);
                const float maxSpeedLimit =
                    (active_mode_ == Mode::SineTrack) ? 1000.0F : ((active_mode_ == Mode::MultiStep) ? 650.0F : 400.0F);
                const float maxTravel = std::clamp(cfg.max_travel_deg, 1.0F, maxTravelLimit);
                const float maxSpeed  = std::clamp(cfg.max_speed_dps, 20.0F, maxSpeedLimit);
                if (travel > maxTravel)
                    return Abort(AbortReason::Travel, lqi, ladrc);
                if (absSpd > maxSpeed)
                    return Abort(AbortReason::Overspeed, lqi, ladrc);
                if (((active_mode_ == Mode::MultiStep && cfg.multi_step_imu != 0U) ||
                     (active_mode_ == Mode::SineTrack && cfg.sine_in_imu != 0U)) &&
                    imu_fresh && std::fabs(imu_pitch_deg) > 32.5F)
                    return Abort(AbortReason::Attitude, lqi, ladrc);

                const std::uint32_t elapsed_ms = now_ms - start_ms_;
                const float         gravityNm  = gimbal::PitchGravityNm(
                    cfg.gravity_horizontal_nm, cfg.gravity_level_deg, imu_fresh, imu_pitch_deg,
                    cfg.gravity_sine_nm);

                float targetDeg    = status_.origin_deg;
                float targetVelDps = 0.0F;
                float torqueNm     = 0.0F;
                bool  finished     = false;

                if (active_mode_ == Mode::GravityHold)
                {
                    constexpr std::uint32_t kSegMs   = 1000U;
                    constexpr std::uint32_t kTotalMs = 12000U;
                    if (elapsed_ms >= kTotalMs)
                    {
                        finished = true;
                    }
                    else
                    {
                        if (imu_fresh)
                        {
                            // 在 IMU ±30° 软限位内做上下往返阶梯扫掠，同时测重力模型与滞回摩擦。
                            static constexpr std::array<float, 12> kImuOffsetsDeg{
                                16.0F, 24.0F, 28.0F, 18.0F, 8.0F, 0.0F,
                                -8.0F, -18.0F, -28.0F, -18.0F, -8.0F, 0.0F};
                            const std::size_t idx = std::min<std::size_t>(
                                elapsed_ms / kSegMs, kImuOffsetsDeg.size() - 1U);
                            const std::uint32_t segElapsedMs = elapsed_ms % kSegMs;
                            const float desiredImu = cfg.gravity_level_deg +
                                                     std::clamp(kImuOffsetsDeg[idx], -29.0F, 29.0F);
                            const float imuErr = desiredImu - imu_pitch_deg;
                            // 仅在每段前 500 ms 推进到位，后 500 ms 冻结目标消除 IMU 量化抖动。
                            const float rateDps = (segElapsedMs < 500U && std::fabs(imuErr) > 0.2F)
                                                      ? std::clamp(imuErr * 16.0F, -110.0F, 110.0F)
                                                      : 0.0F;
                            ramp_target_deg_ += rateDps * dt_s;
                            ramp_target_deg_ = std::clamp(ramp_target_deg_, angle_deg - 10.0F, angle_deg + 10.0F);
                        }
                        else
                        {
                            constexpr float kRampDps = 60.0F;
                            const float     step     = std::clamp(cfg.step_deg, -55.0F, 55.0F);
                            const std::array<float, 6> offsets{
                                -2.0F * step, -step, 0.0F, step, 2.0F * step, 0.0F};
                            const std::size_t idx = std::min<std::size_t>(
                                elapsed_ms / 2000U, offsets.size() - 1U);
                            const float desired = status_.origin_deg + offsets[idx];
                            const float maxStep = kRampDps * dt_s;
                            ramp_target_deg_ += std::clamp(desired - ramp_target_deg_, -maxStep, maxStep);
                        }
                        targetDeg = ramp_target_deg_;
                        if (cfg.use_ladrc != 0U)
                        {
                            if (!ladrc.IsConfigured())
                                return Abort(AbortReason::Config, lqi, ladrc);
                            torqueNm = ladrc.Update(targetDeg, angle_deg, dt_s, 0.0F, gravityNm);
                        }
                        else
                        {
                            if (!lqi.IsConfigured())
                                return Abort(AbortReason::Config, lqi, ladrc);
                            torqueNm = lqi.Update(targetDeg, angle_deg, speed_dps, dt_s, gravityNm);
                        }
                    }
                }
                else if (active_mode_ == Mode::MultiStep)
                {
                    constexpr std::uint32_t kNumSegments = 6U;
                    const std::uint32_t     holdMs       = std::clamp<std::uint32_t>(cfg.step_hold_ms, 400U, 2000U);
                    const std::uint32_t     totalMs      = kNumSegments * holdMs;
                    const float             peakDeg      = std::clamp(std::fabs(cfg.step_deg), 5.0F, 30.0F);
                    const float             midDeg       = (peakDeg >= 15.0F) ? 10.0F : (peakDeg / 3.0F);
                    const float             seq[kNumSegments] = {-peakDeg, 0.0F, peakDeg, midDeg, -midDeg, 0.0F};

                    if (elapsed_ms >= totalMs)
                    {
                        finished = true;
                    }
                    else
                    {
                        const std::uint32_t segIdx = std::min(elapsed_ms / holdMs, kNumSegments - 1U);
                        if (segIdx != active_segment_)
                        {
                            active_segment_ = segIdx;
                            const float desiredSegDeg = seq[segIdx];
                            if (cfg.multi_step_imu != 0U)
                            {
                                if (!imu_fresh)
                                    return Abort(AbortReason::Feedback, lqi, ladrc);
                                // 按展开态标定传动比在分段切换沿一次性映射到电机目标。
                                const float motorPerImuDeg =
                                    (std::isfinite(cfg.sine_motor_per_imu) && cfg.sine_motor_per_imu > 0.0F)
                                        ? cfg.sine_motor_per_imu
                                        : 1.0F;
                                step_target_deg_ = angle_deg + (desiredSegDeg - imu_pitch_deg) * motorPerImuDeg;
                            }
                            else
                            {
                                step_target_deg_ = status_.origin_deg + desiredSegDeg;
                            }
                            step_target_deg_ = std::clamp(
                                step_target_deg_, status_.origin_deg - maxTravel, status_.origin_deg + maxTravel);
                        }
                        targetDeg = step_target_deg_;
                        if (cfg.use_ladrc != 0U)
                        {
                            if (!ladrc.IsConfigured())
                                return Abort(AbortReason::Config, lqi, ladrc);
                            torqueNm = ladrc.Update(targetDeg, angle_deg, dt_s, 0.0F, gravityNm);
                        }
                        else
                        {
                            if (!lqi.IsConfigured())
                                return Abort(AbortReason::Config, lqi, ladrc);
                            torqueNm = lqi.Update(targetDeg, angle_deg, speed_dps, dt_s, gravityNm);
                        }
                    }
                }
                else if (active_mode_ == Mode::MultiSine)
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
                        const float kp  = std::clamp(cfg.exc_stab_kp, 0.02F, 0.5F);
                        const float kd  = std::clamp(cfg.exc_stab_kd, 0.0005F, 0.02F);
                        const float amp = std::clamp(cfg.exc_amplitude_nm, 0.0F, 1.0F);
                        float       exc = 0.0F;
                        if (elapsed_ms >= kBaseMs)
                        {
                            const float excElapsedS = static_cast<float>(elapsed_ms - kBaseMs) * 0.001F;
                            const float excTotalS   = static_cast<float>(durMs - kBaseMs) * 0.001F;
                            exc = amp * MultiSineWaveform(excElapsedS, excTotalS);
                        }
                        torqueNm = kp * (targetDeg - angle_deg) - kd * speed_dps + gravityNm + exc;
                        torqueNm = std::clamp(torqueNm, -torque_limit_nm, torque_limit_nm);
                    }
                }
                else if (active_mode_ == Mode::StepTest)
                {
                    constexpr std::uint32_t kBaseMs = 300U;
                    const std::uint32_t     holdMs  = std::clamp<std::uint32_t>(cfg.step_hold_ms, 200U, 1350U);
                    const std::uint32_t     totalMs = std::min(kBaseMs + 2U * holdMs, kTraceCapacity);
                    const float             step    = std::clamp(cfg.step_deg, -8.0F, 8.0F);

                    if (elapsed_ms >= totalMs)
                    {
                        finished = true;
                    }
                    else
                    {
                        targetDeg = status_.origin_deg +
                                    ((elapsed_ms >= kBaseMs && elapsed_ms < kBaseMs + holdMs) ? step : 0.0F);
                        if (cfg.use_ladrc != 0U)
                        {
                            if (!ladrc.IsConfigured())
                                return Abort(AbortReason::Config, lqi, ladrc);
                            const float mitKdPerDps = std::fmax(0.0F, cfg.mit_kd) * 0.01745329252F;
                            torqueNm     = ladrc.Update(targetDeg, angle_deg, dt_s, 0.0F, gravityNm,
                                                        mitKdPerDps, speed_dps);
                            targetVelDps = ladrc.TrackingVelocity();
                        }
                        else
                        {
                            if (!lqi.IsConfigured())
                                return Abort(AbortReason::Config, lqi, ladrc);
                            torqueNm = lqi.Update(targetDeg, angle_deg, speed_dps, dt_s, gravityNm);
                        }
                    }
                }
                else if (active_mode_ == Mode::SineTrack)
                {
                    constexpr float kRampSec = 0.25F;
                    const std::uint32_t durMs = std::clamp<std::uint32_t>(cfg.sine_duration_ms, 800U, kTraceCapacity);
                    const float         freqHz = std::clamp(cfg.sine_freq_hz, 0.2F, 5.0F);
                    const float         gear   = (cfg.sine_in_imu != 0U && cfg.sine_motor_per_imu > 0.0F)
                                                     ? cfg.sine_motor_per_imu
                                                     : 1.0F;
                    const float         rawAmpDeg = std::clamp(std::fabs(cfg.sine_amp_deg), 0.5F,
                                                               (cfg.sine_in_imu != 0U) ? 15.0F : 60.0F);
                    const float         motorAmpDeg = std::min(rawAmpDeg * gear, maxTravel * 0.85F);

                    if (elapsed_ms >= durMs)
                    {
                        const auto metrics          = sine_metrics_.Compute();
                        status_.sine_rms_err_deg    = metrics.rms_err_deg;
                        status_.sine_max_err_deg    = metrics.max_err_deg;
                        status_.sine_gain_ratio     = metrics.gain_ratio;
                        status_.sine_phase_lag_deg  = metrics.phase_lag_deg;
                        status_.sine_phase_lag_ms   = metrics.phase_lag_ms;
                        finished                    = true;
                    }
                    else
                    {
                        const float elapsedS = static_cast<float>(elapsed_ms) * 0.001F;
                        const auto  exactRef = gimbal::sine::EvaluateSineReference(
                            elapsedS, motorAmpDeg, freqHz, kRampSec);
                        gimbal::sine::TrajectoryPoint ctrlRef = exactRef;

                        if (cfg.sine_simulate_100hz != 0U)
                        {
                            // 模拟自瞄上位机 0x10 帧 100 Hz (10 ms) 下发 (位置, 速度前馈)，1 kHz 控制周期内插值。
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
                        const float fricFfNm = (cfg.sine_use_feedforward != 0U)
                                                   ? gimbal::sine::FrictionFeedforwardNm(
                                                         ctrlRef.vel_dps, cfg.sine_coulomb_nm,
                                                         cfg.sine_viscous_nm_per_dps)
                                                   : 0.0F;
                        const float accelScale = std::clamp(cfg.sine_accel_scale, 0.0F, 2.0F);
                        const float scaledAccel = ctrlRef.accel_dps2 * accelScale;

                        if (cfg.use_ladrc != 0U)
                        {
                            if (!ladrc.IsConfigured())
                                return Abort(AbortReason::Config, lqi, ladrc);
                            const float mitKdPerDps = std::fmax(0.0F, cfg.mit_kd) * 0.01745329252F;
                            if (cfg.sine_use_feedforward != 0U)
                            {
                                // 已知重力 + 摩擦补偿走 gravity 通道，避免 ESO 重复估计已抵消的阻力矩。
                                torqueNm = ladrc.UpdateTrajectory(
                                    targetDeg, ctrlRef.vel_dps, scaledAccel,
                                    angle_deg, dt_s, 0.0F, gravityNm + fricFfNm,
                                    mitKdPerDps, speed_dps);
                                targetVelDps = ctrlRef.vel_dps;
                            }
                            else
                            {
                                torqueNm     = ladrc.Update(targetDeg, angle_deg, dt_s, 0.0F, gravityNm,
                                                            mitKdPerDps, speed_dps);
                                targetVelDps = ladrc.TrackingVelocity();
                            }
                        }
                        else
                        {
                            if (!lqi.IsConfigured())
                                return Abort(AbortReason::Config, lqi, ladrc);
                            float ffNm = gravityNm;
                            if (cfg.sine_use_feedforward != 0U)
                            {
                                const float accelFfNm = (cfg.b0 > 1.0F) ? (scaledAccel / cfg.b0) : 0.0F;
                                ffNm += lqi.SpeedGain() * ctrlRef.vel_dps + accelFfNm + fricFfNm;
                                targetVelDps = ctrlRef.vel_dps;
                            }
                            torqueNm = lqi.Update(targetDeg, angle_deg, speed_dps, dt_s, ffNm);
                        }

                        // 统一按精确解析正弦参考评估稳态幅值比、相位滞后与 RMS 误差（换算为输出单位）。
                        const float metricScale = (cfg.sine_in_imu != 0U && gear > 0.0F) ? (1.0F / gear) : 1.0F;
                        sine_metrics_.Add(elapsedS,
                                          exactRef.pos_deg * metricScale,
                                          (angle_deg - status_.origin_deg) * metricScale);
                    }
                }

                if (finished)
                {
                    status_.phase        = static_cast<std::uint32_t>(Phase::Done);
                    status_.abort_reason = static_cast<std::uint32_t>(AbortReason::None);
                    result.active         = false;
                    result.just_finished  = true;
                    result.target_deg     = angle_deg;
                    result.target_vel_dps = 0.0F;
                    result.torque_nm      = 0.0F;
                    return result;
                }

                if (!std::isfinite(torqueNm))
                    return Abort(AbortReason::Config, lqi, ladrc);

                const std::uint32_t logStepMs =
                    (active_mode_ == Mode::GravityHold) ? 5U : (active_mode_ == Mode::MultiStep ? 4U : 1U);
                const bool logDue = logStepMs <= 1U || elapsed_ms >= next_log_ms_;
                if (trace_buf != nullptr && status_.sample_count < trace_capacity && logDue)
                {
                    if (logStepMs > 1U)
                        next_log_ms_ = ((elapsed_ms / logStepMs) + 1U) * logStepMs;
                    const bool hasLadrcState =
                        (active_mode_ == Mode::StepTest || active_mode_ == Mode::GravityHold ||
                         active_mode_ == Mode::MultiStep || active_mode_ == Mode::SineTrack) &&
                        cfg.use_ladrc != 0U && ladrc.HasEstimate();
                    trace_buf[status_.sample_count] = Sample{
                        .time_ms       = elapsed_ms,
                        .target_deg    = targetDeg - status_.origin_deg,
                        .angle_deg     = angle_deg - status_.origin_deg,
                        .speed_dps     = speed_dps,
                        .torque_cmd_nm = torqueNm,
                        .torque_fb_nm  = torque_fb_nm,
                        .imu_pitch_deg = imu_fresh ? imu_pitch_deg : 0.0F,
                        .z1_deg        = hasLadrcState ? (ladrc.EstimatedPosition() - status_.origin_deg) : 0.0F,
                        .z2_dps        = hasLadrcState ? ladrc.EstimatedVelocity() : 0.0F,
                        .z3_dps2       = hasLadrcState ? ladrc.EstimatedDisturbance() : 0.0F,
                    };
                    ++status_.sample_count;
                }

                result.active         = true;
                result.target_deg     = targetDeg;
                result.target_vel_dps = targetVelDps;
                result.torque_nm      = torqueNm;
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
                          bool           imu_fresh,
                          float          imu_pitch_deg,
                          std::uint32_t  now_ms,
                          float          torque_limit_nm,
                          LQIController& lqi,
                          LADRCInstance& ladrc)
            {
                active_mode_               = static_cast<Mode>(cfg.mode);
                status_                    = {};
                status_.active_seq         = cfg.request_seq;
                status_.active_mode        = cfg.mode;
                status_.origin_deg         = angle_deg;
                status_.origin_imu_pitch_deg = imu_fresh ? imu_pitch_deg : 0.0F;
                status_.ladrc_configured   = ladrc.IsConfigured() ? 1U : 0U;
                ramp_target_deg_           = angle_deg;
                step_target_deg_           = angle_deg;
                active_segment_            = 0xFFFFFFFFU;
                start_ms_                  = now_ms;
                next_log_ms_               = 0U;
                last_vision_pkt_ms_        = 0U;
                next_vision_pkt_ms_        = 0U;
                sine_interp_.Reset();
                const float sineFreq = std::clamp(cfg.sine_freq_hz, 0.2F, 5.0F);
                sine_metrics_.Reset(sineFreq, std::max(0.35F, 0.5F / sineFreq));

                if (!allowed)
                {
                    (void)Abort(AbortReason::Safety, lqi, ladrc);
                    return;
                }
                if (std::fabs(stick) > 0.0F)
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
                const bool needsLadrc = (active_mode_ == Mode::StepTest || active_mode_ == Mode::GravityHold ||
                                         active_mode_ == Mode::MultiStep || active_mode_ == Mode::SineTrack) &&
                                        cfg.use_ladrc != 0U;
                const bool needsLqi   = (active_mode_ == Mode::StepTest || active_mode_ == Mode::GravityHold ||
                                         active_mode_ == Mode::MultiStep || active_mode_ == Mode::SineTrack) &&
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
                                  .target_vel_dps = 0.0F, .torque_nm = 0.0F};
            }

            Mode                                 active_mode_{Mode::Off};
            Status                               status_{};
            std::uint32_t                        last_request_seq_{0U};
            std::uint32_t                        last_ladrc_seq_{0U};
            bool                                 ladrc_initialized_{false};
            std::uint32_t                        start_ms_{0U};
            std::uint32_t                        next_log_ms_{0U};
            std::uint32_t                        active_segment_{0xFFFFFFFFU};
            float                                ramp_target_deg_{0.0F};
            float                                step_target_deg_{0.0F};
            std::uint32_t                        last_vision_pkt_ms_{0U};
            std::uint32_t                        next_vision_pkt_ms_{0U};
            gimbal::sine::VisionTargetInterpolator sine_interp_{};
            gimbal::sine::MetricAccumulator      sine_metrics_{};
    };
} // namespace gimbal::sysid
