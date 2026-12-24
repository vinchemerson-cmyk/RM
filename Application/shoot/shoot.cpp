/** @file shoot.cpp @brief 将遥控拨杆与双摩擦轮速度闭环接入 DJI CAN。 */
#include "shoot.h"
#include "algorithm/angle_math.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "main.h"
#include "ShootConfig.hpp"
#include "task.h"
#include "motor/dji/dji.h"
#include "rc/rc.h"
#include "safety/safety.h"
//todo:摩擦轮积分饱和处理
namespace
{
	osThreadId_t             taskHandle = nullptr;
	DJI_Motor_s*             motors[2]{}; // 左摩擦轮、右摩擦轮
	volatile bool             wheelsReady = false;
	volatile bool             feedPermitted = false;
	shoot::Controller        controller{shoot::kControlConfig};
	constexpr osThreadAttr_t taskAttrs{
		.name = "ShootTask", .stack_size = 3072U, .priority = osPriorityHigh,
	};

	/** @brief 将方向变换同时应用到输出和反馈，保持速度闭环负反馈。 */
	DJI::Motor_Init_Config_s MakeConfig(DJI::Motor_Type_e type, uint32_t id, bool reverse)
	{
		DJI::Motor_Init_Config_s config{};
		config.motor_type                                        = type;
		config.can_init_config.can_handle                        = shoot::kCanHandle;
		config.can_init_config.can_id                             = id;
		config.controller_setting_init_config.close_loop_type    = SPEED_AND_CURRENT_LOOP;
		config.controller_setting_init_config.outer_loop_type    = SPEED_AND_CURRENT_LOOP;
		config.controller_setting_init_config.motor_reverse_flag =
			reverse ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
		config.controller_param_init_config.speed_PID = shoot::kWheelSpeedPid;
		return config;
	}

	/** @brief 模式切换时复位 PID；正常停机短时制动，保护停机直接撤销电流。 */
	void SetMotor(DJI_Motor_s* motor, bool enabled, float speed, float brakeCurrent)
	{
		if (motor == nullptr) return;
		auto& setting = motor->motor_settings;
		if (!enabled && brakeCurrent < 0.0F && motor->enabled)
		{
			if (setting.close_loop_type != CURRENT_LOOP)
				motor->controller.speed_PID.Reset();
			setting.close_loop_type = CURRENT_LOOP;
			setting.speed = 0.0F;
			setting.current = brakeCurrent;
			motor->controller.pid_ref = 0.0F;
			return;
		}
		setting.close_loop_type = SPEED_AND_CURRENT_LOOP;
		setting.current = 0.0F;
		if (!enabled)
		{
			motor->motor_settings.speed = 0.0F;
			motor->controller.pid_ref = 0.0F;
			if (motor->enabled) DJI_Motor_Disable(motor);
			return;
		}
		motor->motor_settings.speed = speed;
		if (!motor->enabled)
			DJI_Motor_Enable(motor);
	}

	void Task(void*)
	{
		shoot::WheelBrake brakes[2]{};
		uint32_t lastTick = osKernelGetTickCount();
		for (;;)
		{
			const uint32_t now = osKernelGetTickCount();
			float          dt  = static_cast<float>(now - lastTick) / 1000.0F;
			lastTick           = now;
			if (dt <= 0.0F) dt = 0.001F;
			const auto       remote = rc::Snapshot();
			Motor_Feedback_s feedback[2]{};
			taskENTER_CRITICAL();
			for (uint8_t i = 0U; i < 2U; ++i)
				if (motors[i] != nullptr)
					feedback[i] = motors[i]->feedback;
			taskEXIT_CRITICAL();
			const uint32_t sampleNow = osKernelGetTickCount();
			const uint32_t frequency = osKernelGetTickFreq();
			// CH5 高于低位阈值才激活摩擦轮；低位关闭。
			const shoot::ControlInput input{
				.allowed            = rc::IsOnline() && safety::ShouldOutput(),
				.wheels_requested   = rc::AboveLowPosition(remote.channels[4]),
				.left_speed_dps     = feedback[0].speed,
				.right_speed_dps    = feedback[1].speed,
				.feedback_fresh     = feedback[0].angle_initialized && feedback[1].angle_initialized &&
				                      angleMath::Fresh(sampleNow, feedback[0].last_update_tick, 30U, frequency) &&
				                      angleMath::Fresh(sampleNow, feedback[1].last_update_tick, 30U, frequency),
			};
			const auto output = controller.Update(input, now, dt);
			for (uint8_t i = 0; i < 2; ++i)
			{
				const float brake = brakes[i].Update(input, output.wheels_enabled, feedback[i].speed, dt);
				SetMotor(motors[i], output.wheels_enabled, output.wheel_speed_dps, brake);
			}

			wheelsReady = output.wheels_ready;
			feedPermitted = output.feed_permitted;
			DJI_Motor_Control(motors, 2U, dt);
			const uint32_t next = now + 1U;
			if (static_cast<int32_t>(next - osKernelGetTickCount()) > 0)
				osDelayUntil(next);
			else
				osDelay(1U);
		}
	}
}

void shoot::Init()
{
	if (taskHandle != nullptr) return;
	motors[0] = DJI_Motor_Init(MakeConfig(DJI::M3508, kLeftFeedbackId, kLeftReverse));
	motors[1] = DJI_Motor_Init(MakeConfig(DJI::M3508, kRightFeedbackId, kRightReverse));
	if (motors[0] == nullptr || motors[1] == nullptr)
		Error_Handler();
	taskHandle = osThreadNew(Task, nullptr, &taskAttrs);
	if (taskHandle == nullptr)
		Error_Handler();
}

bool shoot::WheelsReady()
{
	return wheelsReady;
}

bool shoot::FeedPermitted()
{
	return feedPermitted;
}
