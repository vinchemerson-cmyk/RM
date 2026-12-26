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
			   Finite(config.disturbance_limit) &&
			   Finite(config.td_max_speed) && Finite(config.td_max_accel);
	}

	float Clamp(float value, float min, float max)
	{
		return std::fmax(min, std::fmin(max, value));
	}

	/**
	 * @brief 离散二阶最速跟踪微分器一步推进：输出受最大速度与最大加速度约束的无超调平滑轨线。
	 */
	float StepTrackingDifferentiator(float target, float maxSpeed, float maxAccel, float dt,
									 float& r1, float& r2)
	{
		const float h0     = std::fmax(4.0F * dt, 0.012F);
		const float d      = maxAccel * h0 * h0;
		const float x1     = r1 - target;
		const float a0     = h0 * r2;
		const float y      = x1 + a0;
		const float a1     = std::sqrt(d * (d + 8.0F * std::fabs(y)));
		const float signY  = (y > 0.0F) ? 1.0F : ((y < 0.0F) ? -1.0F : 0.0F);
		const float a2     = a0 + signY * 0.5F * (a1 - d);
		const float a      = (std::fabs(y) <= d) ? (a0 + y) : a2;
		const float signA  = (a > 0.0F) ? 1.0F : ((a < 0.0F) ? -1.0F : 0.0F);
		const float fh     = (std::fabs(a) <= d) ? (-maxAccel * (a / d)) : (-maxAccel * signA);
		const float nextR2 = Clamp(r2 + dt * fh, -maxSpeed, maxSpeed);
		const float effAcc = (nextR2 - r2) / dt;
		r1 += 0.5F * (r2 + nextR2) * dt;
		r2 = nextR2;
		return effAcc;
	}
}

bool LADRCInstance::Configure(const LADRC_Init_Config_s& config)
{
	configured_ = false;
	Reset();

	if (!AllFinite(config) || config.omega_o_rad_s <= 0.0F ||
		config.omega_c_rad_s <= 0.0F || config.b0 == 0.0F ||
		config.sample_period_s <= 0.0F || config.disturbance_limit < 0.0F ||
		config.td_max_speed < 0.0F || config.td_max_accel < 0.0F ||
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
	td_r1_ = td_r2_ = 0.0F;
	u_previous_ = output_ = observer_error_ = 0.0F;
	position_output_ = speed_output_ = 0.0F;
	initialized_ = false;
}

void LADRCInstance::Disable()
{
	configured_ = false;
	Reset();
}

float LADRCInstance::BrakingStopTarget() const
{
	if (!initialized_)
		return 0.0F;
	if (config_.td_max_speed > 0.0F && config_.td_max_accel > 0.0F)
	{
		const float h0 = std::fmax(4.0F * config_.sample_period_s, 0.012F);
		return td_r1_ + (td_r2_ * std::fabs(td_r2_)) / (2.0F * config_.td_max_accel) + 1.5F * h0 * td_r2_;
	}
	return td_r1_;
}

float LADRCInstance::Update(float target, float measurement, float dt_s, float feedforward, float gravity,
							float external_damping_u_per_vel, float measured_vel)
{
	const bool inputsValid = configured_ && Finite(target) && Finite(measurement) &&
							 Finite(feedforward) && Finite(gravity) &&
							 Finite(external_damping_u_per_vel) && Finite(measured_vel) &&
							 Finite(dt_s) && dt_s > 0.0F &&
							 dt_s <= config_.sample_period_s * kMaxDtRatio &&
							 config_.omega_o_rad_s * dt_s <= kMaxObserverBandwidthProduct;
	if (!inputsValid)
	{
		Reset();
		return 0.0F;
	}

	// 首帧把观测器锚定在实测位置，避免 z1 从 0 起步产生虚假的大误差与扰动估计。
	const bool useTd = config_.td_max_speed > 0.0F && config_.td_max_accel > 0.0F;
	if (!initialized_)
	{
		z1_ = measurement;
		td_r1_ = useTd ? measurement : target;
		td_r2_ = 0.0F;
		z2_ = z3_ = u_previous_ = observer_error_ = 0.0F;
		initialized_ = true;
	}

	float tdAccel = 0.0F;
	if (useTd)
	{
		tdAccel = StepTrackingDifferentiator(
			target, config_.td_max_speed, config_.td_max_accel, dt_s, td_r1_, td_r2_);
	}
	else
	{
		td_r1_ = target;
		td_r2_ = 0.0F;
	}

	return StepObserverAndControl(td_r1_, td_r2_, tdAccel, useTd, measurement, dt_s, feedforward, gravity,
								  external_damping_u_per_vel, measured_vel);
}

float LADRCInstance::UpdateTrajectory(float target_pos, float target_vel, float target_accel,
									  float measurement, float dt_s, float feedforward, float gravity,
									  float external_damping_u_per_vel, float measured_vel)
{
	const bool inputsValid = configured_ && Finite(target_pos) && Finite(target_vel) &&
							 Finite(target_accel) && Finite(measurement) &&
							 Finite(feedforward) && Finite(gravity) &&
							 Finite(external_damping_u_per_vel) && Finite(measured_vel) &&
							 Finite(dt_s) && dt_s > 0.0F &&
							 dt_s <= config_.sample_period_s * kMaxDtRatio &&
							 config_.omega_o_rad_s * dt_s <= kMaxObserverBandwidthProduct;
	if (!inputsValid)
	{
		Reset();
		return 0.0F;
	}

	if (!initialized_)
	{
		z1_ = measurement;
		z2_ = z3_ = u_previous_ = observer_error_ = 0.0F;
		initialized_ = true;
	}

	td_r1_ = target_pos;
	td_r2_ = target_vel;
	const bool capPosVel = config_.td_max_speed > 0.0F;
	return StepObserverAndControl(td_r1_, td_r2_, target_accel, capPosVel, measurement, dt_s, feedforward, gravity,
								  external_damping_u_per_vel, measured_vel);
}

float LADRCInstance::StepObserverAndControl(float ref_pos, float ref_vel, float ref_accel, bool cap_pos_vel,
											float measurement, float dt_s, float feedforward, float gravity,
											float external_damping_u_per_vel, float measured_vel)
{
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

	// 启用限速保护时对位置误差等效回拉速度限幅（±min(450°/s, td_max_speed)）：
	// 小误差段刚度与抗扰满转矩完全不变，大角度外力按偏释放时以受控速度平滑回位而不过冲弹飞。
	float posTerm = kp_ * (ref_pos - z1_);
	if (cap_pos_vel)
	{
		const float maxPosVel = std::fmin(450.0F, config_.td_max_speed);
		const float posVel    = Clamp(0.5F * config_.omega_c_rad_s * (ref_pos - z1_), -maxPosVel, maxPosVel);
		posTerm               = kd_ * posVel;
	}
	const float u0   = posTerm + kd_ * (ref_vel - z2_) + ref_accel;
	position_output_ = posTerm / config_.b0;
	speed_output_    = kd_ * (ref_vel - z2_) / config_.b0;
	float       u    = (u0 - z3_) / config_.b0 + feedforward + gravity;
	if (!Finite(u) || !Finite(position_output_) || !Finite(speed_output_))
	{
		Reset();
		return 0.0F;
	}
	u = Clamp(u, config_.output_min, config_.output_max);

	// 饱和后必须把"真正施加的净控制输出"（含驱动器侧已知 20 kHz MIT 速度阻尼力矩）回灌给观测器，
	// 并扣除已建模重力项，避免 z3 与电机端 MIT Kd 互搏或重复补偿重力。
	const float extDampingU = external_damping_u_per_vel > 0.0F
								  ? external_damping_u_per_vel * (ref_vel - measured_vel)
								  : 0.0F;
	u_previous_     = Clamp(u + extDampingU, config_.output_min, config_.output_max) - gravity;
	output_         = u;
	observer_error_ = error;
	return u;
}
