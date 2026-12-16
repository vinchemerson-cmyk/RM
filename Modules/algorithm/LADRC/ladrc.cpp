/**
 * @file ladrc.cpp
 * @brief 二阶 LADRC 的离散实现；不依赖 HAL、RTOS 或具体执行器。
 */
#include "ladrc.h"

#include <cmath>

namespace
{
	/** @brief 前向欧拉下观测器离散极点为 1-wo*dt；留足稳定裕度。 */
	constexpr float kMaxObserverBandwidthProduct = 0.25F;
	/** @brief 允许的最大实际周期相对标称周期的倍数，超过即认为调度异常。 */
	constexpr float kMaxDtRatio = 4.0F;

	bool Finite(float value)
	{
		return std::isfinite(value);
	}

	bool AllFinite(const LADRC_Init_Config_s& config)
	{
		return Finite(config.omega_o_rad_s) && Finite(config.omega_c_rad_s) &&
			   Finite(config.b0) && Finite(config.sample_period_s) &&
			   Finite(config.output_min) && Finite(config.output_max) &&
			   Finite(config.disturbance_limit);
	}

	float Clamp(float value, float min, float max)
	{
		return std::fmax(min, std::fmin(max, value));
	}
}

bool LADRCInstance::Configure(const LADRC_Init_Config_s& config)
{
	configured_ = false;
	Reset();

	if (!AllFinite(config) || config.omega_o_rad_s <= 0.0F ||
		config.omega_c_rad_s <= 0.0F || config.b0 == 0.0F ||
		config.sample_period_s <= 0.0F || config.disturbance_limit < 0.0F ||
		config.output_min >= config.output_max ||
		config.output_min > 0.0F || config.output_max < 0.0F)
		return false;

	if (config.omega_o_rad_s * config.sample_period_s > kMaxObserverBandwidthProduct)
		return false;

	config_ = config;
	beta1_  = 3.0F * config.omega_o_rad_s;
	beta2_  = 3.0F * config.omega_o_rad_s * config.omega_o_rad_s;
	beta3_  = config.omega_o_rad_s * config.omega_o_rad_s * config.omega_o_rad_s;
	kp_     = config.omega_c_rad_s * config.omega_c_rad_s;
	kd_     = 2.0F * config.omega_c_rad_s;
	configured_ = true;
	return true;
}

void LADRCInstance::Reset()
{
	z1_ = z2_ = z3_ = 0.0F;
	u_previous_ = output_ = observer_error_ = 0.0F;
	position_output_ = speed_output_ = 0.0F;
	initialized_ = false;
}

void LADRCInstance::Disable()
{
	configured_ = false;
	Reset();
}

float LADRCInstance::Update(float target, float measurement, float dt_s, float feedforward, float gravity)
{
	const bool inputsValid = configured_ && Finite(target) && Finite(measurement) &&
							 Finite(feedforward) && Finite(gravity) &&
							 Finite(dt_s) && dt_s > 0.0F &&
							 dt_s <= config_.sample_period_s * kMaxDtRatio &&
							 config_.omega_o_rad_s * dt_s <= kMaxObserverBandwidthProduct;
	if (!inputsValid)
	{
		Reset();
		return 0.0F;
	}

	// 首帧把观测器锚定在实测位置，避免 z1 从 0 起步产生虚假的大误差与扰动估计。
	if (!initialized_)
	{
		z1_ = measurement;
		z2_ = z3_ = u_previous_ = observer_error_ = 0.0F;
		initialized_ = true;
	}

	const float error = z1_ - measurement;
	const float dz1   = z2_ - beta1_ * error;
	const float dz2   = z3_ - beta2_ * error + config_.b0 * u_previous_;
	const float dz3   = -beta3_ * error;
	z1_ += dz1 * dt_s;
	z2_ += dz2 * dt_s;
	z3_ += dz3 * dt_s;

	if (config_.disturbance_limit > 0.0F)
		z3_ = Clamp(z3_, -config_.disturbance_limit, config_.disturbance_limit);

	if (!Finite(z1_) || !Finite(z2_) || !Finite(z3_))
	{
		Reset();
		return 0.0F;
	}

	const float u0 = kp_ * (target - z1_) - kd_ * z2_;
	position_output_ = kp_ * (target - z1_) / config_.b0;
	speed_output_    = -kd_ * z2_ / config_.b0;
	float       u  = (u0 - z3_) / config_.b0 + feedforward + gravity;
	if (!Finite(u) || !Finite(position_output_) || !Finite(speed_output_))
	{
		Reset();
		return 0.0F;
	}
	u = Clamp(u, config_.output_min, config_.output_max);

	// 饱和后必须把"真正施加的净控制输出"回灌给观测器，并扣除已建模重力项，避免 z3 重复补偿。
	u_previous_     = u - gravity;
	output_         = u;
	observer_error_ = error;
	return u;
}
