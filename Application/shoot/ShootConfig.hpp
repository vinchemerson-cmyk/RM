/** @file ShootConfig.hpp @brief 发射机构硬件默认值及控制参数；上板前按接线、拨盘槽数核对。 */
#pragma once
#include "fdcan.h"
#include "shoot_control.h"
#include "../../Modules/algorithm/PID/pid.h"

namespace shoot
{
	inline FDCAN_HandleTypeDef* const kCanHandle         = &hfdcan2;
	inline constexpr uint32_t         kRightFeedbackId   = 0x202U;
	inline constexpr uint32_t         kLeftFeedbackId    = 0x204U;
	static_assert(kLeftFeedbackId != kRightFeedbackId, "Friction wheels must use distinct CAN IDs");
	inline constexpr bool             kRightReverse      = false;
	inline constexpr bool             kLeftReverse       = true;
	inline constexpr ControlConfig    kControlConfig{
		.wheel_speed_dps           = 36000.0F, // 三电机联调：转子 1000 RPM，不使用发射用 6000 RPM。
		.wheel_acceleration_dps2   = 26000.0F, // 1000 RPM/s。
		.wheel_ready_tolerance_dps = 300.0F,
	};
	inline constexpr PID_Init_Config_s kWheelSpeedPid{
		.kp           = 0.04F, .ki              = 0.05F, .kd = 0.0F,
		.output_min   = -8000.0F, .output_max   = 8000.0F,
		.integral_min = -4000.0F, .integral_max = 4000.0F,
	};
}
