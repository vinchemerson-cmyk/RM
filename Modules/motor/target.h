//
// Created by 19923 on 2026/10/23.
//

#ifndef INFANTRY_H723_SPEED_TARGET_H
#define INFANTRY_H723_SPEED_TARGET_H
#include <algorithm>
#include <cmath>
#include <cstdint>

/**
 * @brief 单轴速度目标的限速/斜坡参数；这是目标整形，不是PI增益或电流上限。
 * @note 该结构成员没有默认值；使用MotorSpeedTargetLimits limits{}可清零，但随后仍须填写正数。
 *       目标、速度上限必须属于同一轴/同一单位层；应用层建议使用输出轴°/s。
 */
struct MotorSpeedTargetLimits
{
	float max_speed_dps;     // 目标速度绝对值上限，°/s，正反方向共用同一上限。
	float acceleration_dps2; // 增大速度幅值时的最大变化率，°/s²。
	float dcceleration_dps2; // 降低幅值/反向先退至零时的最大变化率，°/s²；保留现有成员拼写。

	/** @brief 三项都必须有限且严格大于0，避免NaN、无穷大、零上限进入斜坡计算。 */
	[[nodiscard]] bool IsValid() const
	{
		return std::isfinite(max_speed_dps) &&
			   std::isfinite(acceleration_dps2) &&
			   std::isfinite(dcceleration_dps2) &&
			   max_speed_dps > 0.0f &&
			   acceleration_dps2 > 0.0f &&
			   dcceleration_dps2 > 0.0f;
	}
};

/**
 * @brief 保存上一次速度目标，每周期把新指令平滑推进到可执行目标。
 * @note 不读取实际转速、不控制电流、不发送CAN；目标速度不代表电机实际已达到该速度。
 *       当前底盘WheelVelocityPlanner已在车体层加斜坡，不宜不加分析再逐轮叠加本类。
 */
class MotorSpeedTarget
{
	public:
		/** @brief 立即清零目标；不经过减速斜坡，也不会自动向驱动发停止指令。 */
		void Reset()
		{
			target_dps_ = 0.0F;
		}

		/**
		 * @brief 更新一次速度目标，返回经过速度及加减速约束的指令。
		 * @param requested_dps 希望达到的有符号角速度，°/s，不是编码器测量值。
		 * @param limits 速度/加减速上限，由调用方保存，可在每次调用时传入。
		 * @param dt_s 实际更新间隔，单位秒，必须大于0；任务层另行检查周期是否超时。
		 * @return 最新目标速度，°/s；参数异常时清零目标并返回0，不保留旧速度。
		 */
		float Step(float requested_dps,
			const MotorSpeedTargetLimits& limits,
			float dt_s)
		{
			if (!limits.IsValid() ||
			!std::isfinite(requested_dps) ||
			!std::isfinite(dt_s) || dt_s <= 0.0F)//输入合法性检测
			{
				Reset(); // 输入异常立即撤销旧目标，不沿着旧斜坡继续运动。
				return target_dps_;
			}

			// 正负方向对称限速；这里限制的是最终目标幅值，随后仍要经过斜坡约束。
			if (requested_dps > limits.max_speed_dps)
				requested_dps = limits.max_speed_dps;
			else if (requested_dps < -limits.max_speed_dps)
				requested_dps = -limits.max_speed_dps;

			// 反向时先减速到零，下一周期再向相反方向加速。
			const bool reversing =
				(target_dps_ > 0.0F && requested_dps < 0.0F) ||
				(target_dps_ < 0.0F && requested_dps > 0.0F);

			// 若正负号相反，本周期目标先设0；只有后续周期已到0，才开始向新方向加速。
			const float goal = reversing ? 0.0F : requested_dps;
			// 比较幅值而不是带符号大小：从-10到-20同样是加速，从-20到-10则是减速。
			const bool accelerating =
				std::fabs(goal) > std::fabs(target_dps_);//std::fabs求浮点数绝对值

			// 加速和减速使用不同配置，可独立设置起步柔和程度与制动速度。
			const float rate = accelerating
				? limits.acceleration_dps2
				: limits.dcceleration_dps2;

			const float max_change = rate * dt_s; // °/s²乘s，得到本周期允许变化的速度量，°/s。
			float change = goal - target_dps_;    // 目标相对上次已生成指令的差，不是电机的速度误差。

			// 差值已经在范围内就直接到达goal；超过范围则本周期只推进max_change。
			if (change > max_change)
				change = max_change;
			else if (change < -max_change)
				change = -max_change;

			target_dps_ += change; // 保存斜坡状态，下周期从这里继续，不每次重新从0起步。
			return target_dps_;
		}

		/** @brief 只读出上次生成的目标，不推进时间、不重新计算斜坡。 */
		[[nodiscard]] float Target() const
		{
			return target_dps_;
		}

	private:
		float target_dps_{}; // 斜坡后的目标速度，°/s；默认0，不是编码器反馈。
};

/** @brief 将连续物理位置还原为 13 位单圈计数；不能先截掉 MIT 协议的跨量程圈数。 */
inline uint16_t MotorRawAngleFromRadians(float position_rad)
{
	if (!std::isfinite(position_rad)) return 0U;
	constexpr float kTwoPi = 6.283185307179586F;
	float turns = position_rad / kTwoPi;
	turns -= std::floor(turns);
	return static_cast<uint16_t>(turns * 8192.0F) & 0x1FFFU;
}


/**
 * @brief 计算跨越 0/8191 边界时的最短编码器增量。
 * @param previous 上次 13 位编码器读数。
 * @param current 当前 13 位编码器读数。
 * @return [-4095, 4096] 范围内的计数差。
 * @note 两次有效反馈之间转动必须小于半圈，否则无法判定真实转数。
 */
 constexpr int16_t MotorEncoderDelta(uint16_t previous, uint16_t current)
{
	int32_t delta = static_cast<int32_t>(current & 0x1FFFU) -
					static_cast<int32_t>(previous & 0x1FFFU);
	if (delta > 4096)
		delta -= 8192;
	else if (delta < -4096)
		delta += 8192;
	return static_cast<int16_t>(delta);
}

/**
 * @brief 相对编码器零点的机械行程；continuous 只能在确认可连续旋转后启用。
 * @note 非连续轴的 min_deg/max_deg 必须实测，且各自在零点的 ±180 度内。
 */
struct MotorAngleLimits
{
	bool     calibrated{}; //是否初始化
	bool     continuous{};//连续
	uint16_t zero_raw{}; //todo
	float    min_deg{};  //todo
	float    max_deg{};  //todo

	/** @brief 是否初始化 */
	// [[nodiscard]] constexpr bool IsConfigured() const
	// {
	// 	return continuous || (calibrated && zero_raw < 8192U &&
	// 						  min_deg > -180.0F && max_deg < 180.0F && min_deg < max_deg);
	// }

	/**
	 * @brief 速度调试时端点禁止向外驱动，允许向行程内退回；不是位置保持环。
	 * @param raw 当前原始编码器值，调用方须先确认收到过合法反馈。
	 * @param feedback_reverse 是否反转反馈坐标。
	 * @param speed_dps 反馈坐标中的目标速度；越界或到端点时零目标也撤输出。
	 * @return 标定有效、输入合法且速度方向允许时返回true。
	 */
	[[nodiscard]] bool AllowsSpeed(uint16_t raw, bool feedback_reverse, float speed_dps) const
	{
		if (
		    // !IsConfigured() ||
		    raw >= 8192U || !std::isfinite(speed_dps))
			return false;
		if (continuous)
			return true;
		const float relative = static_cast<float>(MotorEncoderDelta(zero_raw, raw)) *
							   (360.0F / 8192.0F) * (feedback_reverse ? -1.0F : 1.0F);
		if (relative <= min_deg)
			return speed_dps > 0.0F;
		if (relative >= max_deg)
			return speed_dps < 0.0F;
		return true;
	}
};



/** @brief 记录角度目标及校准零点在连续角度坐标中的偏移。 */
class MotorAngleTarget
{
	public:
		/** @brief 清空目标；首次反馈或重新使能时必须重新同步。 */
		void Reset()
		{
			ready_           = false;
			target_deg_      = 0.0F;
			zero_offset_deg_ = 0.0F;
		}

		/**
		 * @brief 将目标对齐当前实测角度，避免启动时自行寻找零点。
		 * @param limits
		 * @return 校准有效且当前位置处于行程内时返回 true。
		 */
		bool Sync(const MotorAngleLimits& limits, float total_deg, uint16_t raw,
				  uint32_t                epoch, bool   feedback_reverse)
		{
			Reset();

			//是否限位没配置好或角度不是有限值
			if (
			    // !limits.IsConfigured() ||
			    !std::isfinite(total_deg))
				return false;

			if (!limits.continuous)
			{
				const float relative = static_cast<float>(MotorEncoderDelta(limits.zero_raw, raw)) *
									   (360.0F / 8192.0F) * (feedback_reverse ? -1.0F : 1.0F);
				if (relative < limits.min_deg || relative > limits.max_deg)
					return false;
				zero_offset_deg_ = total_deg - relative;
			}

			target_deg_ = total_deg;
			epoch_      = epoch;
			ready_      = true;
			return true;
		}

		/**
		 * @brief 按摇杆速度积分目标，并将非连续轴目标限制在实测边界内。
		 * @return 更新后的连续角度目标；调用前必须成功 Sync()。
		 */
		float Step(const MotorAngleLimits& limits, float stick, float max_rate_dps, float dt_s)
		{
			if (!ready_ || !std::isfinite(stick) || !std::isfinite(max_rate_dps) ||
				!std::isfinite(dt_s) || max_rate_dps < 0.0F || dt_s <= 0.0F)
				return target_deg_;

			if (stick > 1.0F) stick = 1.0F;
			if (stick < -1.0F) stick = -1.0F;
			float next = target_deg_ + stick * max_rate_dps * dt_s;
			if (!limits.continuous)
			{
				const float lower = zero_offset_deg_ + limits.min_deg;
				const float upper = zero_offset_deg_ + limits.max_deg;
				if (next < lower) next = lower;
				if (next > upper) next = upper;
			}
			target_deg_ = next;
			return target_deg_;
		}

		/** @brief 直接更新连续角度目标（非连续轴按行程边界钳位）；调用前必须成功 Sync()。 */
		bool SetTarget(const MotorAngleLimits& limits, float desired_deg)
		{
			if (!ready_ || !std::isfinite(desired_deg))
				return false;
			if (!limits.continuous)
			{
				const float lower = zero_offset_deg_ + limits.min_deg;
				const float upper = zero_offset_deg_ + limits.max_deg;
				desired_deg       = std::clamp(desired_deg, lower, upper);
			}
			target_deg_ = desired_deg;
			return true;
		}

		/** @brief 将限位轴的单圈编码器目标转换为连续角度，并按最大速率推进。 */
		[[nodiscard]] bool StepToRaw(const MotorAngleLimits& limits, uint16_t raw, bool feedback_reverse,
									 float max_rate_dps, float dt_s)
		{
			if (!ready_ || limits.continuous || !limits.AllowsSpeed(raw, feedback_reverse, 0.0F) ||
				!std::isfinite(max_rate_dps) || max_rate_dps <= 0.0F || !std::isfinite(dt_s) || dt_s <= 0.0F)
				return false;

			const float degrees_per_count = (360.0F / 8192.0F) * (feedback_reverse ? -1.0F : 1.0F);
			const float destination = zero_offset_deg_ + MotorEncoderDelta(limits.zero_raw, raw) * degrees_per_count;
			const float max_step = max_rate_dps * dt_s;
			if (!std::isfinite(max_step))
				return false;
			target_deg_ = std::clamp(destination, target_deg_ - max_step, target_deg_ + max_step);
			return true;
		}

		/** @brief 判断当前连续角度是否仍在标定行程内。 */
		[[nodiscard]] bool Contains(const MotorAngleLimits& limits, float total_deg) const
		{
			if (!ready_ || !std::isfinite(total_deg))
				return false;
			return limits.continuous ||
				   (total_deg >= zero_offset_deg_ + limits.min_deg &&
					total_deg <= zero_offset_deg_ + limits.max_deg);
		}

		[[nodiscard]] bool     Ready() const { return ready_; }
		[[nodiscard]] uint32_t Epoch() const { return epoch_; }//时间戳
		[[nodiscard]] float    Target() const { return target_deg_; }

	private:
		float    target_deg_{};
		float    zero_offset_deg_{};
		uint32_t epoch_{};
		bool     ready_{};
};

#endif //INFANTRY_H723_SPEED_TARGET_H
