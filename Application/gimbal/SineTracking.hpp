/**
 * @file SineTracking.hpp
 * @brief 自瞄旋转装甲板（正弦期望轨迹）跟踪工具：软启正弦发生器、100 Hz (位置+速度) 前馈插值器、
 *        摩擦前馈与在线单频幅值/相位/RMS 误差评估器。无 HAL/RTOS 依赖，可在宿主机测试。
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "algorithm/angle_math.h"

namespace gimbal::sine
{
    inline constexpr float kPi    = 3.14159265358979323846F;
    inline constexpr float kTwoPi = 6.28318530717958647692F;

    struct TrajectoryPoint
    {
        float pos_deg{};
        float vel_dps{};
        float accel_dps2{};
    };

    /**
     * @brief 生成带平滑余弦窗软启的解析正弦轨迹（零起始速度与加速度冲击）。
     * @param elapsed_s 距离测试开始的时间，单位秒。
     * @param amp_deg   稳态正弦幅值，单位度。
     * @param freq_hz   正弦频率，单位 Hz。
     * @param ramp_s    软启渐变时长，单位秒（0 表示无软启）。
     */
    inline TrajectoryPoint EvaluateSineReference(float elapsed_s, float amp_deg, float freq_hz,
                                                 float ramp_s = 0.25F)
    {
        if (!std::isfinite(elapsed_s) || !std::isfinite(amp_deg) || !std::isfinite(freq_hz) ||
            elapsed_s < 0.0F || freq_hz <= 0.0F)
            return {};

        const float omega = kTwoPi * freq_hz;
        const float phase = omega * elapsed_s;
        const float s     = std::sin(phase);
        const float c     = std::cos(phase);

        const float basePos   = amp_deg * s;
        const float baseVel   = amp_deg * omega * c;
        const float baseAccel = -amp_deg * omega * omega * s;

        if (ramp_s <= 0.0F || elapsed_s >= ramp_s)
            return {basePos, baseVel, baseAccel};

        // 升余弦窗 w(t) = 0.5*(1 - cos(pi*t/T))，在 t=0 处 w=0, w'=0，确保零初速度与连续加速度。
        const float k    = kPi / ramp_s;
        const float u    = k * elapsed_s;
        const float w    = 0.5F * (1.0F - std::cos(u));
        const float dw   = 0.5F * k * std::sin(u);
        const float d2w  = 0.5F * k * k * std::cos(u);

        return {
            .pos_deg    = w * basePos,
            .vel_dps    = dw * basePos + w * baseVel,
            .accel_dps2 = d2w * basePos + 2.0F * dw * baseVel + w * baseAccel,
        };
    }

    /**
     * @brief 光滑库仑摩擦 + 粘滞阻尼前馈，消除正弦波峰换向平顶。
     */
    inline float FrictionFeedforwardNm(float vel_dps, float coulomb_nm, float viscous_nm_per_dps,
                                       float smooth_vel_dps = 15.0F)
    {
        if (!std::isfinite(vel_dps))
            return 0.0F;
        float torque = 0.0F;
        if (std::isfinite(coulomb_nm) && coulomb_nm != 0.0F)
        {
            const float scale = (std::isfinite(smooth_vel_dps) && smooth_vel_dps > 1.0F) ? smooth_vel_dps : 15.0F;
            torque += coulomb_nm * std::tanh(vel_dps / scale);
        }
        if (std::isfinite(viscous_nm_per_dps) && viscous_nm_per_dps != 0.0F)
            torque += viscous_nm_per_dps * vel_dps;
        return torque;
    }

    /**
     * @brief 适配自瞄 0x10 100 Hz (位置 + 速度前馈) 控制帧的 1 kHz 轨迹插值与加速度估计器。
     * @note 上位机每 10 ms 下发 (angle_deg, vel_dps)；控制环每 1 ms 调用 Sample() 获取平滑插值轨迹，
     *       避免 100 Hz 零阶保持台阶激励高频震动，并从速度流一阶低通估计惯量加速度前馈。
     */
    class VisionTargetInterpolator
    {
    public:
        void Reset()
        {
            initialized_    = false;
            has_prev_vel_   = false;
            pkt_pos_deg_    = 0.0F;
            pkt_vel_dps_    = 0.0F;
            prev_vel_dps_   = 0.0F;
            est_accel_dps2_ = 0.0F;
            age_s_          = 0.0F;
        }

        /**
         * @brief 注入一帧 100 Hz 上位机控制目标（角度与角速度均已换算为 deg / deg/s）。
         * @param dt_pkt_s 距离上一帧控制包的实际间隔（秒），用于加速度差分估计。
         */
        void PushPacket(float pos_deg, float vel_dps, float dt_pkt_s,
                        float accel_lpf_tau_s = 0.005F, float max_accel_dps2 = 8000.0F)
        {
            if (!std::isfinite(pos_deg) || !std::isfinite(vel_dps))
                return;

            if (has_prev_vel_ && std::isfinite(dt_pkt_s) && dt_pkt_s >= 0.002F && dt_pkt_s <= 0.1F)
            {
                const float rawAccel = (vel_dps - prev_vel_dps_) / dt_pkt_s;
                const float tau      = (std::isfinite(accel_lpf_tau_s) && accel_lpf_tau_s > 0.0F)
                                           ? accel_lpf_tau_s : 0.0F;
                const float alpha    = (tau > 0.0F) ? (dt_pkt_s / (tau + dt_pkt_s)) : 1.0F;
                est_accel_dps2_ += alpha * (rawAccel - est_accel_dps2_);
                if (std::isfinite(max_accel_dps2) && max_accel_dps2 > 0.0F)
                    est_accel_dps2_ = std::clamp(est_accel_dps2_, -max_accel_dps2, max_accel_dps2);
            }
            else if (!has_prev_vel_)
            {
                est_accel_dps2_ = 0.0F;
            }

            pkt_pos_deg_  = pos_deg;
            pkt_vel_dps_  = vel_dps;
            prev_vel_dps_ = vel_dps;
            has_prev_vel_ = true;
            initialized_  = true;
            age_s_        = 0.0F;
        }

        /**
         * @brief 在 1 kHz 控制周期内推进外推时间并返回当前时刻平滑参考轨迹。
         * @param wrap180 true 时对位置执行 [-180, 180) 归一化（用于 Yaw 世界系）。
         */
        TrajectoryPoint Sample(float dt_s, bool wrap180 = false, float max_extrap_s = 0.025F)
        {
            if (!initialized_)
                return {};
            if (std::isfinite(dt_s) && dt_s > 0.0F)
                age_s_ += dt_s;
            const float t = std::clamp(age_s_, 0.0F, std::max(0.0F, max_extrap_s));

            float pos = pkt_pos_deg_ + pkt_vel_dps_ * t + 0.5F * est_accel_dps2_ * t * t;
            if (wrap180)
                pos = angleMath::Wrap180(pos);
            const float vel = pkt_vel_dps_ + est_accel_dps2_ * t;
            return {pos, vel, est_accel_dps2_};
        }

        [[nodiscard]] bool  Initialized() const { return initialized_; }
        [[nodiscard]] float EstimatedAccelDps2() const { return est_accel_dps2_; }

    private:
        bool  initialized_{false};
        bool  has_prev_vel_{false};
        float pkt_pos_deg_{0.0F};
        float pkt_vel_dps_{0.0F};
        float prev_vel_dps_{0.0F};
        float est_accel_dps2_{0.0F};
        float age_s_{0.0F};
    };

    struct TrackingMetrics
    {
        float rms_err_deg{};
        float max_err_deg{};
        float gain_ratio{};
        float phase_lag_deg{};
        float phase_lag_ms{};
    };

    /**
     * @brief O(1) 内存单频正弦跟踪质量评估器：统计稳态 RMS/最大误差，并用单频正交相关计算幅值比与相位滞后。
     */
    class MetricAccumulator
    {
    public:
        void Reset(float freq_hz, float settle_s)
        {
            freq_hz_      = (std::isfinite(freq_hz) && freq_hz > 0.0F) ? freq_hz : 1.0F;
            settle_s_     = (std::isfinite(settle_s) && settle_s >= 0.0F) ? settle_s : 0.0F;
            count_        = 0U;
            err_sq_sum_   = 0.0;
            max_abs_err_  = 0.0F;
            ref_sin_sum_  = 0.0;
            ref_cos_sum_  = 0.0;
            meas_sin_sum_ = 0.0;
            meas_cos_sum_ = 0.0;
        }

        void Add(float elapsed_s, float ref_deg, float meas_deg)
        {
            if (elapsed_s < settle_s_ || !std::isfinite(ref_deg) || !std::isfinite(meas_deg))
                return;
            const float err    = ref_deg - meas_deg;
            const float absErr = std::fabs(err);
            max_abs_err_       = std::max(max_abs_err_, absErr);
            err_sq_sum_ += static_cast<double>(err) * static_cast<double>(err);

            const double phi = static_cast<double>(kTwoPi) * static_cast<double>(freq_hz_) *
                               static_cast<double>(elapsed_s);
            const double s = std::sin(phi);
            const double c = std::cos(phi);
            ref_sin_sum_  += static_cast<double>(ref_deg) * s;
            ref_cos_sum_  += static_cast<double>(ref_deg) * c;
            meas_sin_sum_ += static_cast<double>(meas_deg) * s;
            meas_cos_sum_ += static_cast<double>(meas_deg) * c;
            ++count_;
        }

        [[nodiscard]] TrackingMetrics Compute() const
        {
            TrackingMetrics out{};
            if (count_ == 0U)
                return out;

            out.rms_err_deg = static_cast<float>(std::sqrt(err_sq_sum_ / static_cast<double>(count_)));
            out.max_err_deg = max_abs_err_;

            const double refMag  = std::hypot(ref_sin_sum_, ref_cos_sum_);
            const double measMag = std::hypot(meas_sin_sum_, meas_cos_sum_);
            if (refMag > 1e-6 && measMag > 1e-6)
            {
                out.gain_ratio = static_cast<float>(measMag / refMag);
                // 对 x(t) = A*sin(wt - phi) = A*cos(phi)*sin(wt) - A*sin(phi)*cos(wt)：
                // <x, sin> ~ A*cos(phi), <x, cos> ~ -A*sin(phi) => phi = atan2(-<x, cos>, <x, sin>)。
                const double refPhase  = std::atan2(-ref_cos_sum_, ref_sin_sum_);
                const double measPhase = std::atan2(-meas_cos_sum_, meas_sin_sum_);
                double lagRad = measPhase - refPhase;
                while (lagRad > static_cast<double>(kPi))
                    lagRad -= static_cast<double>(kTwoPi);
                while (lagRad < -static_cast<double>(kPi))
                    lagRad += static_cast<double>(kTwoPi);
                out.phase_lag_deg = static_cast<float>(lagRad * (180.0 / static_cast<double>(kPi)));
                out.phase_lag_ms  = out.phase_lag_deg / (360.0F * freq_hz_) * 1000.0F;
            }
            return out;
        }

    private:
        float         freq_hz_{1.0F};
        float         settle_s_{0.0F};
        std::uint32_t count_{0U};
        double        err_sq_sum_{0.0};
        float         max_abs_err_{0.0F};
        double        ref_sin_sum_{0.0};
        double        ref_cos_sum_{0.0};
        double        meas_sin_sum_{0.0};
        double        meas_cos_sum_{0.0};
    };
} // namespace gimbal::sine
