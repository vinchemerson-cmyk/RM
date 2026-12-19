/** @file dmmotor.cpp @brief MIT驱动，整理自原MSC1309实现；不含普通PID分支。 */
#include "dmmotor.h"
#include <algorithm>
#include <limits>
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

namespace
{
	DMMotorInstance motors[DM_MOTOR_CNT]{};
	uint8_t         motorcount{}; //电机数量
	uint8_t         cycle{};      //分频系数

	HAL_StatusTypeDef Send(DMMotorInstance& motor, const classicCan::Input& input)
	{
		if (motor.feedback_only || (motor.motor_can_instance == nullptr && motor.motor_fdcan_instance == nullptr))
			return HAL_ERROR;
		++motor.tx_enqueue_attempts;
		HAL_StatusTypeDef status = HAL_ERROR;
		if (motor.motor_fdcan_instance != nullptr)
		{
			// FD 控制器上的帧载荷仍是 8 字节，由 BSP 标记为 FD 帧，并按控制器配置决定是否切换数据段速率。
			Fdcan::Input fd_input{};
			fd_input.tx_len = input.tx_len;
			std::copy(input.tx_buffer.begin(), input.tx_buffer.end(), fd_input.tx_buffer.begin());
			status = motor.motor_fdcan_instance->Transmit(fd_input);
		}
		else
		{
			status = motor.motor_can_instance->Transmit(input);
		}
		if (status != HAL_OK) ++motor.tx_enqueue_failures;
		return status;
	}

	/**
	 * @brief 发送命令
	 * @param motor
	 * @param command
	 * @return
	 */
	HAL_StatusTypeDef SendMode(DMMotorInstance& motor, DMMotor_Mode_e command)
	{
		// 模式帧使用 8 字节，最后一个字节为命令。
		classicCan::Input input{};
		input.tx_len = 8U;
		input.tx_buffer.fill(0xFFU);
		input.tx_buffer[7] = static_cast<uint8_t>(command);
		return Send(motor, input); // 只填报文，不memset CAN实例。
	}

	bool FeedbackFreshLocked(const DMMotorInstance& motor, uint32_t now)
	{
		return motor.rx_init_flag != 0 &&
			   now - motor.measure.last_update_tick <= motor.feedback_timeout_ms;
	}

	/**
	 * @brief 发送控制帧
	 * @param motor 控制对象
	 * @param active 是否允许控制
	 * @return 本次入队成功或暂缓发送时返回 true
	 */
	bool SendControl(DMMotorInstance& motor, bool active)
	{
		if (motor.wait_for_initial_feedback)
		{
			taskENTER_CRITICAL();
			const uint32_t now           = osKernelGetTickCount();
			const bool     feedbackFresh = FeedbackFreshLocked(motor, now);
			taskEXIT_CRITICAL();
			if (!feedbackFresh)
				return true;
		}
		if (motor.control_period_ticks != 0U)
		{
			const uint32_t now = osKernelGetTickCount();
			if (motor.control_tx_started && now - motor.last_control_tx_tick < motor.control_period_ticks)
				return true;
			motor.control_tx_started   = true;
			motor.last_control_tx_tick = now;
		}
		dmProtocol::Command command{};
		if (active)
		{
			const float sign = motor.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0F : 1.0F;//<-反转标志
			command          = {
				.position = sign * motor.MIT_controller.ref_angle,
				.velocity = sign * motor.MIT_controller.ref_speed,
				.torque   = sign * motor.MIT_controller.ref_torque,
				.kp      = motor.MIT_controller.Kp,
				.kd       = motor.MIT_controller.Kd
			};
		}
		classicCan::Input input{};
		input.tx_len = 8U;
		std::array<uint8_t, 8> mitFrame{};
		const bool             valid = dmProtocol::Pack(command, motor.protocol_limits, mitFrame);
		if (!valid)
		{
			motor.stop_flag = MOTOR_STOP;
			if (!dmProtocol::Pack({}, motor.protocol_limits, mitFrame))
				return false;
		}
		std::copy(mitFrame.begin(), mitFrame.end(), input.tx_buffer.begin());
		return Send(motor, input) == HAL_OK && valid;//<-发送
	}

    /**
     * @brief 把 CAN 实例收到的反馈解码到电机测量值；经典与 FD 实例的输出结构相同。
     * @param motor 反馈所属的电机
     * @param instance 收到这一帧的 CAN 实例
     * @param master_id 该实例登记的命令 ID，用来核对反馈帧中的电机 ID
     */
    template <class Instance>
    void StoreFeedback(DMMotorInstance& motor, Instance& instance, uint32_t master_id)
	{
		// BSP 检查 ID 和帧格式，MIT 解码器检查反馈长度。

		const auto&          [rx_len, rx_buffer] = instance.output;
		dmProtocol::Feedback raw{};
		if (!dmProtocol::Unpack(rx_buffer.data(), rx_len, motor.protocol_limits, raw) ||
			raw.motor_id != master_id)//解析反馈帧,原始数据暂时存到Feedback.raw里
			return;

		const auto sign       = motor.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0F : 1.0F;//反转标志
		const auto position   = sign * raw.position;
		auto&       feedback   = motor.measure;
		const float span       = motor.protocol_limits.position_max - motor.protocol_limits.position_min;//电机最大运动行程

		if (motor.rx_init_flag == 0)
		{
			feedback.position      = position;
			feedback.last_position = position;
			feedback.total_position = position;
			motor.rx_init_flag     = 1;
		}else
		{
			// 先把上一帧的值保存下来，
			feedback.last_position = feedback.position;
		    //再判断是否跨圈。
			if (position - feedback.last_position > span * 0.5F && feedback.total_round > INT32_MIN)
				--feedback.total_round;
			else if (position - feedback.last_position < -span * 0.5F && feedback.total_round < INT32_MAX)
				++feedback.total_round;
			feedback.position       = position;
			feedback.total_position = position + static_cast<float>(feedback.total_round) * span;
		}
		feedback.velocity         = sign * raw.velocity;//速率
		feedback.torque           = sign * raw.torque;//扭矩
		feedback.state            = raw.state;//{@see DMMotor_Err_state_e}
		feedback.T_Mos            = raw.mos_temperature;
		feedback.T_Rotor          = raw.rotor_temperature;
		feedback.last_update_tick = osKernelGetTickCount();
		
		++motor.feedback_sequence;
		motor.cycles_since_feedback             = 0;
		instance.feedback_tick = feedback.last_update_tick;
	}

    /** 经典模式控制器的接收回调。 */
    void DecodeFeedback(classicCanType* attribute)
	{
		if (attribute == nullptr || attribute->module_handle == nullptr) return;
		auto& motor = *static_cast<DMMotorInstance*>(attribute->module_handle);
		if (motor.motor_can_instance == nullptr) return;
		StoreFeedback(motor, *motor.motor_can_instance, attribute->master_id);
	}

    /**
     * @brief FD 模式控制器的接收回调。BSP 的 FD 后端只接受 FD 格式的帧，电机以经典帧回复时收不到反馈。
     */
    void DecodeFdFeedback(FdcanType* attribute)
	{
		if (attribute == nullptr || attribute->module_handle == nullptr) return;
		auto& motor = *static_cast<DMMotorInstance*>(attribute->module_handle);
		if (motor.motor_fdcan_instance == nullptr) return;
		StoreFeedback(motor, *motor.motor_fdcan_instance, attribute->master_id);
	}

    /** @brief 同一控制器上，反馈 ID 或命令 ID 不得与已注册的电机重复；空指针表示该电机不使用这个后端。 */
    template <class Instance>
    bool ConflictsRegistration(const Instance* instance, const MIT_Init_Config_s& config)
    {
        return instance != nullptr && instance->dependency.hcan == config.can_init_config.can_handle &&
               (instance->attribute.can_id == config.can_init_config.can_id ||
                instance->attribute.master_id == config.can_init_config.master_id);
    }
}

DMMotorInstance* MITMotorInit(const MIT_Init_Config_s* config)
{
	if (config == nullptr || motorcount >= DM_MOTOR_CNT || config->can_init_config.can_handle == nullptr ||
		config->can_init_config.master_id == 0U || config->can_init_config.master_id > 0xFU ||
		config->can_init_config.can_id > 0x7FFU || !dmProtocol::Valid(config->protocol_limits) ||
		config->feedback_timeout_ms == 0U || config->feedback_timeout_ms >= 0x80000000U ||
		!std::isfinite(config->controller_param_init_config.Kp) ||
		!std::isfinite(config->controller_param_init_config.Kd) ||
		config->controller_param_init_config.Kp < 0.0F || config->controller_param_init_config.Kp > config->
																									protocol_limits.
																									kp_max ||
		config->controller_param_init_config.Kd < 0.0F || config->controller_param_init_config.Kd > config->
																									protocol_limits.
																									kd_max ||
		(config->motor_reverse_flag != MOTOR_DIRECTION_NORMAL && config->motor_reverse_flag != MOTOR_DIRECTION_REVERSE))
		return nullptr;
	for (uint8_t i = 0U; i < motorcount; ++i)
		if (ConflictsRegistration(motors[i].motor_can_instance, *config) ||
			ConflictsRegistration(motors[i].motor_fdcan_instance, *config))
			return nullptr;

	auto& motor                  = motors[motorcount];
	motor                        = {};
	motor.motor_reverse_flag     = config->motor_reverse_flag;
	motor.protocol_limits        = config->protocol_limits;
	motor.feedback_timeout_ms    = config->feedback_timeout_ms;
	motor.control_period_ticks   = config->control_period_ticks;
	motor.wait_for_initial_feedback = config->wait_for_initial_feedback;
	motor.feedback_only             = config->feedback_only;
	motor.MIT_controller.Kp      = config->controller_param_init_config.Kp;
	motor.MIT_controller.Kd      = config->controller_param_init_config.Kd;
	auto can_config              = config->can_init_config;
	can_config.can_callback_func = DecodeFeedback;
	can_config.module_handle     = &motor;
	if (config->can_init_config.can_handle->Init.FrameFormat == FDCAN_FRAME_CLASSIC)
	{
		motor.motor_can_instance = DmCan::Register(can_config);
		if (motor.motor_can_instance == nullptr) return nullptr;
	}
	else
	{
		// 控制器为 FD 模式：字段与经典配置相同，只是回调类型不同。
		FdcanConfigType fd_config{};
		fd_config.can_handle        = config->can_init_config.can_handle;
		fd_config.master_id         = config->can_init_config.master_id;
		fd_config.can_id            = config->can_init_config.can_id;
		fd_config.use_fifo          = config->can_init_config.use_fifo;
		fd_config.can_callback_func = DecodeFdFeedback;
		fd_config.module_handle     = &motor;
		motor.motor_fdcan_instance  = DmFdCan::Register(fd_config);
		if (motor.motor_fdcan_instance == nullptr) return nullptr;
	}
	++motorcount;
	return &motor;
}

void DMMotorClearError(DMMotorInstance* motor)
{
	if (motor == nullptr || motor->stop_flag != MOTOR_STOP) return;
	(void)SendMode(*motor, DM_CMD_CLEAR_ERROR);
}

bool DMMotorEnableForFeedback(DMMotorInstance* motor)
{
	if (motor == nullptr || motor->stop_flag != MOTOR_STOP)
		return false;
	// 每次使能帧前先发清错帧；清错帧入队失败不阻止使能帧。
	(void)SendMode(*motor, DM_CMD_CLEAR_ERROR);
	return SendMode(*motor, DM_CMD_MOTOR_MODE) == HAL_OK;
}

void DMMotorEnable(DMMotorInstance* motor)
{
	if (motor == nullptr)
		return;
	taskENTER_CRITICAL();
	motor->enable_sequence = motor->feedback_sequence;
	taskEXIT_CRITICAL();
	motor->enable_tick    = osKernelGetTickCount();
	// 每次使能帧前先发清错帧；清错帧入队失败不阻止使能帧。
	(void)SendMode(*motor, DM_CMD_CLEAR_ERROR);
	motor->enable_pending = SendMode(*motor, DM_CMD_MOTOR_MODE) == HAL_OK;
	if (motor->enable_pending)
	{
		motor->stop_flag = MOTOR_ENABLE;
	} else
	{
		motor->stop_flag = MOTOR_STOP;
	}
}

void DMMotorStop(DMMotorInstance* motor)
{
	if (motor == nullptr) return;
	motor->stop_flag                = MOTOR_STOP;
	motor->enable_pending           = false;
	motor->MIT_controller.ref_angle = motor->MIT_controller.ref_speed = motor->MIT_controller.ref_torque = 0.0F;
	motor->MIT_controller.Kd        = 0.0F;
	(void)SendControl(*motor, false);
}

void DMMotorDisable(DMMotorInstance* motor)
{
	if (motor == nullptr) return;
	DMMotorStop(motor);
	(void)SendMode(*motor, DM_CMD_RESET_MODE);
}

void DMMotorCaliEncoder(DMMotorInstance* motor)
{
	if (motor == nullptr || motor->stop_flag != MOTOR_STOP) return;
	// 非阻塞；只是入队，不能当成电机已完成重设。
	if (SendMode(*motor, DM_CMD_ZERO_POSITION) == HAL_OK)
	{
		taskENTER_CRITICAL();
		motor->rx_init_flag        = 0;
		motor->measure.total_round = 0;
		taskEXIT_CRITICAL();
	}
}

void DMMotorSetMITAngle(DMMotorInstance* motor, float angle_rad)
{
	if (motor != nullptr) motor->MIT_controller.ref_angle = angle_rad;
}

void DMMotorSetMITSpeed(DMMotorInstance* motor, float speed_rad_s)
{
	if (motor != nullptr) motor->MIT_controller.ref_speed = speed_rad_s;
}

void DMMotorSetMITTorque(DMMotorInstance* motor, float torque_nm)
{
	if (motor != nullptr) motor->MIT_controller.ref_torque = torque_nm;
}

void DMMotorSetMITDamping(DMMotorInstance* motor, float kd)
{
	if (motor != nullptr && std::isfinite(kd))
		motor->MIT_controller.Kd = std::fmax(0.0F, std::fmin(motor->protocol_limits.kd_max, kd));
}

void DMMotorTask()
{
	if (motorcount == 0U)
	{
		return;
	}
	for (uint8_t i = 0U; i < motorcount; ++i)
	{
		auto& motor = motors[i];
		if (motor.feedback_only)
			continue;
		taskENTER_CRITICAL();
		const uint32_t now               = osKernelGetTickCount();
		const auto     feedback          = motor.measure;
		const bool     seen              = motor.rx_init_flag != 0;
		const uint32_t feedback_sequence = motor.feedback_sequence;
		if (motor.cycles_since_feedback < std::numeric_limits<int>::max())
			++motor.cycles_since_feedback;
		taskEXIT_CRITICAL();
		const bool fresh = seen && now - feedback.last_update_tick <= motor.feedback_timeout_ms;
		if (motor.enable_pending)
		{
			if (fresh && feedback_sequence != motor.enable_sequence && feedback.state == DM_STATE_ENABLE)
				motor.enable_pending = false;
			else if (now - motor.enable_tick > motor.feedback_timeout_ms)
			{
				motor.enable_pending = false;
				motor.stop_flag      = MOTOR_STOP;
			}
		}
		if (!motor.enable_pending && seen && (!fresh || feedback.state != DM_STATE_ENABLE))
			motor.stop_flag = MOTOR_STOP;
		const bool active = motor.stop_flag == MOTOR_ENABLE && !motor.enable_pending && fresh && feedback.state ==
							DM_STATE_ENABLE;
		// 输出未放行时使用零转矩目标。配置了首帧门控的轴先等待反馈。
		if (!SendControl(motor, active))
			motor.stop_flag = MOTOR_STOP;
	}
}
