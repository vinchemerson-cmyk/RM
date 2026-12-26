/**
 * @file ladrc.h
 * @brief 与 HAL 和具体设备无关的二阶线性自抗扰控制器 (LADRC)。
 *
 * 被控对象约定: y'' = f(y, y', d, t) + b0 * u
 *   f 为「总扰动」(未建模动态、摩擦、重力、负载变化、外扰)，由三阶线性扩张
 *   状态观测器 (LESO) 在线估计并在控制律中前馈补偿；b0 是输入增益的标称估计，
 *   不要求精确，b0 与实际增益的偏差会被并入 f 一起估计。
 *
 * LESO (连续形式, e = z1 - y):
 *   z1' = z2 - beta1*e
 *   z2' = z3 - beta2*e + b0*u
 *   z3' =      -beta3*e
 *   带宽参数化: beta1 = 3*wo, beta2 = 3*wo^2, beta3 = wo^3
 *   z1/z2/z3 分别估计位置、速度与总扰动。
 *
 * 控制律:
 *   u0 = kp*(r - z1) - kd*z2
 *   u  = (u0 - z3) / b0
 *   kp = wc^2, kd = 2*wc，闭环近似临界阻尼二阶系统。
 *
 * 实现要点:
 *   - 前向欧拉离散；dt 固定 1 kHz 时要求 wo*dt <= 0.25，否则观测器离散极点
 *     接近或超出单位圆，Configure()/Update() 会拒绝该配置或该周期。
 *   - 观测器使用上一周期「实际施加」的、已限幅的 u，输出饱和时不会让 z2 失真。
 *   - 首帧用 measurement 初始化 z1、其余状态清零，避免上电时估计量冲击。
 *   - 输出与总扰动估计均限幅；任何非有限状态立即复位并输出零。
 *
 * 生命周期与 PIDInstance 一致: 每个控制环一个实例。
 *   Configure() 校验参数并清空历史；Reset() 只清历史、保留配置；
 *   Disable() 停用并清状态，再次使用前须重新 Configure()。
 *   Update() 的 dt_s 必须为正且不超过标称周期的 4 倍，非法输入返回 0 并清空状态。
 *
 * @note 本实现是二阶对象 (力矩/电流 -> 角度)。一阶速度对象 (电流 -> 转速)
 *       需要二阶 LESO 变体，不要用当前参数直接套用到速度环。
 */

#ifndef INFANTRY_H723_LADRC_H
#define INFANTRY_H723_LADRC_H

/**
 * @brief LADRC 参数；时间单位为秒，输出范围由具体执行器决定。
 * @note 输出区间必须包含 0，否则无法保证异常时收敛到零输出。
 */
struct LADRC_Init_Config_s
{
	float omega_o_rad_s{};   ///< LESO 观测器带宽，rad/s，必须 > 0 且 wo*sample_period_s <= 0.25。
	float omega_c_rad_s{};   ///< 控制器带宽，rad/s，必须 > 0；通常取 wo 的 1/3 ~ 1/5。
	float b0{};              ///< 输入增益估计 (u -> y'')，必须非零；符号须与实际对象一致。
	float sample_period_s{}; ///< 标称控制周期，单位秒，必须 > 0。
	float output_min{};      ///< 输出下限，单位由调用方约定 (如 N·m 或电流指令码)。
	float output_max{};      ///< 输出上限；区间必须包含 0。
	float disturbance_limit{}; ///< |z3| 限幅，单位与 f 相同；0 表示不限幅。
	float td_max_speed{};      ///< 跟踪微分器最大速度 (unit/s，0 表示关闭 TD)。
	float td_max_accel{};      ///< 跟踪微分器最大加速度 (unit/s²，0 表示关闭 TD)。
};

/**
 * @brief 单个二阶 LADRC 控制环的完整状态。
 * @note 反馈由调用方以 measurement 传入；本类不读取任何硬件。
 */
class LADRCInstance
{
	public:
		/**
		 * @brief 校验参数、由带宽推导增益并清空历史状态。
		 * @return 参数合法时返回 true；非法配置不会启用控制器。
		 */
		bool Configure(const LADRC_Init_Config_s& config);

		/** @brief 清空观测器历史与上一周期输出；停机、掉线或重新使能时调用。 */
		void Reset();

		/** @brief 停用控制器并清空状态；再次使用前必须重新 Configure()。 */
		void Disable();

		/**
		 * @brief 更新观测器并计算一次控制输出。
		 * @param target 目标值，与 measurement 使用相同单位。
		 * @param measurement 本次反馈值。
		 * @param dt_s 距离上次调用的实际时间，单位秒且必须大于零。
		 * @param feedforward 在限幅前叠加的已知前馈项，观测器使用合成后的限幅输出。
		 * @param gravity 已建模的重力/负载补偿项，从回灌观测器的控制量中扣除，避免 z3 重复补偿。
		 * @return 限幅后的执行器输出；配置或输入无效时返回零并清空状态。
		 */
		float Update(float target, float measurement, float dt_s, float feedforward = 0.0F, float gravity = 0.0F,
					 float external_damping_u_per_vel = 0.0F, float measured_vel = 0.0F);

		/**
		 * @brief 按外部平滑轨迹（期望位置、速度、加速度）更新观测器并计算控制输出，绕开 TD 相位滞后。
		 * @note 适用于自瞄 100 Hz 速度前馈插值或正弦波轨迹跟踪；仍保留 ESO 总扰动补偿与位置回拉限速保护。
		 */
		float UpdateTrajectory(float target_pos, float target_vel, float target_accel,
							   float measurement, float dt_s, float feedforward = 0.0F, float gravity = 0.0F,
							   float external_damping_u_per_vel = 0.0F, float measured_vel = 0.0F);

		/** @brief 返回上一次计算的位置项等价输出（限幅前，含 1/b0 折算）。 */
		[[nodiscard]] float PositionOutput() const { return position_output_; }

		/** @brief 返回上一次计算的速度阻尼项等价输出（限幅前，含 1/b0 折算）。 */
		[[nodiscard]] float SpeedOutput() const { return speed_output_; }

		/** @brief 查询观测器是否已用首帧反馈完成锚定。 */
		[[nodiscard]] bool HasEstimate() const { return initialized_; }

		/** @brief 返回上一次计算的输出 (异常返回零后也为零)。 */
		[[nodiscard]] float Output() const { return output_; }

		/** @brief 查询是否已载入合法参数。 */
		[[nodiscard]] bool IsConfigured() const { return configured_; }

		/** @brief 观测器估计的位置，供诊断与整定使用。 */
		[[nodiscard]] float EstimatedPosition() const { return z1_; }

		/** @brief 观测器估计的速度，供诊断与整定使用。 */
		[[nodiscard]] float EstimatedVelocity() const { return z2_; }

		/** @brief 观测器估计的总扰动 z3，供诊断与重力/摩擦辨识使用。 */
		[[nodiscard]] float EstimatedDisturbance() const { return z3_; }

		/** @brief 上一周期的观测误差 e = z1 - y。 */
		[[nodiscard]] float ObserverError() const { return observer_error_; }

		/** @brief 跟踪微分器当前的平滑参考位置 r1。 */
		[[nodiscard]] float TrackingTarget() const { return td_r1_; }

		/** @brief 跟踪微分器当前的参考速度 r2。 */
		[[nodiscard]] float TrackingVelocity() const { return td_r2_; }

		/** @brief 按当前 TD 速度与最大减速度计算的零超调平滑刹车终点 r1 + r2*|r2|/(2*a)。 */
		[[nodiscard]] float BrakingStopTarget() const;

	private:
		float StepObserverAndControl(float ref_pos, float ref_vel, float ref_accel, bool cap_pos_vel,
									 float measurement, float dt_s, float feedforward, float gravity,
									 float external_damping_u_per_vel, float measured_vel);

		LADRC_Init_Config_s config_{};
		float               beta1_{}, beta2_{}, beta3_{}; ///< LESO 增益。
		float               kp_{},    kd_{};              ///< 控制律增益。
		float               z1_{},    z2_{}, z3_{};       ///< 位置 / 速度 / 总扰动估计。
		float               td_r1_{}, td_r2_{};           ///< 跟踪微分器平滑位置与参考速度。
		float               u_previous_{};                ///< 上一周期实际施加的 (已限幅) 输出。
		float               output_{};                    ///< 本周期输出。
		float               position_output_{}, speed_output_{};
		float               observer_error_{};            ///< 上一周期观测误差。
		bool                configured_{};                ///<是否配置过
		bool                initialized_{};               ///< 是否已用首帧反馈锚定观测器。
};

#endif // INFANTRY_H723_LADRC_H
