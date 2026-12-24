/** @file shoot_control.h
 *  @brief 云台板摩擦轮爬升与就绪控制。
 *  @todo 摩擦轮震动对IMU的影响
 */
#pragma once
#include <cmath>
#include <cstdint>

namespace shoot
{
    /** @brief 所有速度、角度均为电机转子轴单位，反馈方向在电机驱动中归一化。 */
    struct ControlConfig
    {
        //摩擦轮参数
        //todo:待解决:魔数
        float    wheel_speed_dps{};           //todo: 转子目标转速 6000 RPM
        float    wheel_acceleration_dps2{};   //转子加速度
        float    wheel_ready_tolerance_dps{}; //转子与目标速度容忍误差
        uint32_t wheel_ready_hold_ms{200U};   //就绪容忍时长
    };

    struct ControlInput
    {
        bool  allowed{};                           //是否允许输入
        bool  wheels_requested{};                  //是否开启摩擦轮
        float left_speed_dps{}, right_speed_dps{}; //摩擦轮转子反馈
        bool  feedback_fresh{};
    };

    struct ControlOutput
    {
        bool  wheels_enabled{};  //是否使能摩擦轮
        float wheel_speed_dps{}; //摩擦轮转速
        bool  wheels_ready{};    //是否准备好摩擦轮
        bool  feed_permitted{};  // 首次达速后保持，正常掉速不撤销拨弹许可。
    };

    // 仅正常撤销运行请求时制动。两轮分别退出，反馈方向已由 DJI 驱动归一化。
    class WheelBrake
    {
    public:
        float Update(const ControlInput& input, bool running, float speed_dps, float dt)
        {
            constexpr float maxCurrentRaw = 800.0F;
            constexpr float releaseDps = 300.0F; // 50 RPM
            constexpr float taperDps = 6000.0F;
            constexpr float timeoutS = 8.0F;
            if (!input.allowed || !input.feedback_fresh || !std::isfinite(input.left_speed_dps) ||
                !std::isfinite(input.right_speed_dps) || !std::isfinite(speed_dps) ||
                !(dt > 0.0F && dt <= 0.05F))
            {
                remaining_ = 0.0F;
                return 0.0F;
            }
            if (input.wheels_requested)
            {
                remaining_ = running ? timeoutS : 0.0F;
                return 0.0F;
            }
            if (speed_dps <= releaseDps || remaining_ <= dt)
            {
                remaining_ = 0.0F;
                return 0.0F;
            }
            remaining_ -= dt;
            return -maxCurrentRaw * std::fmin(1.0F, (speed_dps - releaseDps) / (taperDps - releaseDps));
        }

    private:
        float remaining_{};
    };

    class Controller
    {
        public:
            explicit Controller(const ControlConfig& config = {}) : config_(config)
            {
            }

            /** @brief 急停、摩擦轮关闭或反馈异常时，清除摩擦轮目标。 */
            void Reset()
            {
                wheel_speed_    = 0.0F;
                ready_tracking_ = false;
                qualified_ = false;
            }

            /** @brief 每个控制周期更新摩擦轮目标和就绪判定。 */
            ControlOutput Update(const ControlInput& input, uint32_t now, float dt_s)
            {
                ControlOutput output{};
                if (!input.allowed || !input.wheels_requested || !input.feedback_fresh ||
                    !std::isfinite(dt_s) || dt_s <= 0.0F || dt_s > 0.05F ||
                    !std::isfinite(input.left_speed_dps) || !std::isfinite(input.right_speed_dps))
                {
                    Reset();
                    return output;
                }
                output.wheels_enabled = true;

                //wheel_speed_限幅
                wheel_speed_ = std::fmin(config_.wheel_speed_dps,
                                         wheel_speed_ + config_.wheel_acceleration_dps2 * dt_s);

                output.wheel_speed_dps = wheel_speed_;

                //速度是否达标
                const bool speedReached = wheel_speed_ >= config_.wheel_speed_dps &&
                                          std::fabs(input.left_speed_dps - config_.wheel_speed_dps) <= config_.
                                          wheel_ready_tolerance_dps &&
                                          std::fabs(input.right_speed_dps - config_.wheel_speed_dps) <= config_.
                                          wheel_ready_tolerance_dps;
                if (!speedReached)
                    ready_tracking_ = false;
                else if (!ready_tracking_) //如果速度达标
                {
                    ready_tracking_ = true;
                    ready_since_    = now;
                }
                output.wheels_ready = ready_tracking_ && now - ready_since_ >= config_.wheel_ready_hold_ms;
                if (input.left_speed_dps <= 0.0F || input.right_speed_dps <= 0.0F)
                    qualified_ = false;
                else if (output.wheels_ready)
                    qualified_ = true;
                output.feed_permitted = qualified_;
                return output;
            }

        private:
            ControlConfig config_{};
            float         wheel_speed_{};
            bool          ready_tracking_{};
            bool          qualified_{};
            uint32_t      ready_since_{};
    };
}
