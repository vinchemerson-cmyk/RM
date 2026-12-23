/** @file chassis.cpp @brief 底盘模式、云台跟随、四全向轮解算与速度闭环。 */
#include "chassis.h"
#include <algorithm>
#include <cmath>
#include <optional>
#include "bsp_log.h"
#include "RobotCommand.hpp"
#include "ChassisConfig.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "communication/interboard.h"
#include "gimbal/GimbalConfig.hpp"
#include "message_center/message_center.h"
#include "motor/dm/dmmotor.h"
#include "RobotConfig.hpp"
#include "imu/ExamenPitch.h"

namespace
{
    // 匿名命名空间内的状态仅供本文件使用，对外通过Init和快照接口访问。
    // 四轮各自保存电机实例和快照；PI历史位于motor->controller.speed_PID，不在这里重复保存。
    struct ChassisSingleMotor
    {
        DJI_Motor_s*                  motor{};    // DJI_Motor_Init返回的实例；nullptr表示尚未注册成功。
        chassis::WheelControlSnapshot snapshot{}; // 最后一个控制周期的诊断数据，供其他任务读取。
    };

    std::array<ChassisSingleMotor, chassis::kWheelCount> wheels{}; // 轮序始终为FL/FR/BL/BR。
    DJI_Motor_s*                                         feederMotor{};
    DMMotorInstance*                                     yawEncoderMonitor{};
    chassis::WheelVelocityPlanner                        planner{}; // 车体斜坡、全向轮逆解及统一轮速限幅。
    chassis::ExternalMotionSample externalMotion{};
    bool externalMotionSeen{};
    chassis::YawFollower                                 yawFollower{};
    chassis::InertialFollow                              inertialFollow{};
    Publisher_t*                                         yawOdometryPublisher{};
    feeder::Controller                                   feederController{kFeederControlConfig};
    osThreadId_t                                         taskHandle{};            // RTOS任务句柄，不是电机指针；非空表示创建任务成功。
    bool                                                 registrationAttempted{}; // 记录是否开始占用驱动静态池；部分失败后禁止自动重复注册。
    Subscriber_t*                                        commandSubscriber{};     // 底盘速度指令订阅者；仅启用板间通信且注册成功时非空。
    Subscriber_t*                                        safetySubscriber{};      // 云台板转发的安全状态订阅者。
    Subscriber_t*                                        followSubscriber{};
    Subscriber_t*                                        feederCommandSubscriber{};
    uint32_t                                             periodTicks{}; // 绝对调度周期，单位tick；原设计由ValidateConfiguration赋值。
    constexpr osThreadAttr_t                             taskAttrs{
        .name = "ChassisTask", .stack_size = 2048U, .priority = osPriorityHigh, // 栈大小单位为字节。
    };

    /** @brief 用RTOS tick判断一份数据是否仍在毫秒超时范围内；恰好到达超时点即失效。 */
    bool Fresh(uint32_t now, uint32_t sample, uint32_t timeoutMs)
    {
        // now-sample先按uint32_t求差，允许正常计数回绕；调用方仍须区分从未收到数据。
        // 比较“tick差*1000”和“毫秒上限*tick频率”，避免默认tick必然等于1ms。
        // 乘法前提升为uint64_t，减少长时间差乘1000时的整数溢出风险。
        return angleMath::Fresh(now, sample, timeoutMs, osKernelGetTickFreq());
    }

    bool ReadDirectYaw(float& relativeDeg, const chassis::YawFollowState* reference)
    {
        if (yawEncoderMonitor == nullptr || !kYawAngleLimits.calibrated)
            return false;

        taskENTER_CRITICAL();
        const bool seen = yawEncoderMonitor->rx_init_flag != 0;
        const float position = yawEncoderMonitor->measure.total_position;
        const float velocity = yawEncoderMonitor->measure.velocity;
        const uint32_t receivedTick = yawEncoderMonitor->measure.last_update_tick;
        const uint32_t now = osKernelGetTickCount();
        taskEXIT_CRITICAL();

        if (!seen || !std::isfinite(position) || !Fresh(now, receivedTick, chassis::kYawFollowEncoderTimeoutMs))
            return false;

        const float physicalPosition = kYawMotorReverse ? -position : position;
        const float directDeg = YawRelativeHeadingFromEncoder(MotorRawAngleFromRadians(physicalPosition));
        static bool referenceAligned = false;
        static float referenceOffsetDeg = 0.0F;
        // 单板重启可能让两侧记住的 MIT 跨量程圈数不同，静止时用一次转发角度对齐参考。
        constexpr float kReferenceSyncRateDps = 1.0F;
        if (!referenceAligned && reference != nullptr &&
            std::fabs(velocity) <= kReferenceSyncRateDps * angleMath::kDegToRad)
        {
            referenceOffsetDeg = angleMath::Wrap180(static_cast<float>(reference->relative_yaw_cdeg) / 100.0F - directDeg);
            referenceAligned = true;
        }
        relativeDeg = angleMath::Wrap180(directDeg + referenceOffsetDeg);
        return true;
    }

    // 下板电机总线由本任务发送；恢复期间暂停向该实例提交控制帧。
    class MotorCanRecovery
    {
    public:
        bool Poll(FDCAN_HandleTypeDef* handle, uint32_t now)
        {
            if (handle == nullptr || handle->Instance == nullptr)
                return false;
            auto& can = *handle->Instance;
            const uint32_t control = can.CCCR;
            if ((control & FDCAN_CCCR_INIT) == 0U)
            {
                // 正常工作期间避免读 PSR，以保留其中的最后一次协议错误。
                if (phase_ == Phase::Active)
                    return true;
                if ((can.PSR & FDCAN_PSR_BO) != 0U)
                    return false;
                phase_ = Phase::Active;
                return true;
            }

            if ((can.PSR & FDCAN_PSR_BO) == 0U)
                return false;

            if (phase_ != Phase::Hold)
            {
                phase_ = Phase::Hold;
                busOffTick_ = now;
            }

            // CCE 在 INIT 下清空本实例的 FIFO 和待发请求，避免上线时补发旧指令。
            if ((control & FDCAN_CCCR_CCE) == 0U)
                SET_BIT(can.CCCR, FDCAN_CCCR_CCE);
            if (Fresh(now, busOffTick_, kHoldMs) || (can.CCCR & FDCAN_CCCR_CCE) == 0U || can.TXBRP != 0U)
                return false;

            // HAL 仍处于 BUSY。释放硬件设置的 INIT，由控制器执行总线空闲检测。
            CLEAR_BIT(can.CCCR, FDCAN_CCCR_INIT);
            phase_ = Phase::Synchronizing;
            return false;
        }

    private:
        enum class Phase { Active, Hold, Synchronizing };
        static constexpr uint32_t kHoldMs = 100U;
        Phase phase_{Phase::Active};
        uint32_t busOffTick_{};
    };

    void PublishYawOdometry(float headingDeg, uint16_t epoch, uint32_t now, uint32_t tickFrequency)
    {
        static uint32_t lastTick{};
        static uint16_t lastEpoch{};
        static float lastHeadingDeg{};
        if (yawOdometryPublisher == nullptr ||
            angleMath::Fresh(now, lastTick, chassis::kYawOdometryPeriodMs, tickFrequency))
            return;

        chassis::YawOdometry state{};
        state.version = chassis::kYawOdometryVersion;
        state.epoch = epoch;
        if (epoch != 0U)
        {
            state.heading_cdeg = static_cast<int16_t>(std::lround(headingDeg * 100.0F));
            if (lastEpoch == epoch)
            {
                const float elapsedS = static_cast<float>(now - lastTick) / static_cast<float>(tickFrequency);
                const float rateDdps = angleMath::Wrap180(headingDeg - lastHeadingDeg) * 10.0F / elapsedS;
                state.rate_ddps = static_cast<int16_t>(std::lround(std::clamp(rateDdps, -32767.0F, 32767.0F)));
            }
        }
        lastTick = now;
        lastEpoch = epoch;
        lastHeadingDeg = headingDeg;
        (void)PubPushMessageAt(yawOdometryPublisher, &state, now);
    }

    /** @brief 为一轮生成速度PI配置；仅填写参数，不注册、不使能、不发CAN。 */
    DJI::Motor_Init_Config_s MakeChassisMotorConfig(const ChassisWheelHardware& hardware)
    {
        DJI::Motor_Init_Config_s config{}; // 值初始化：未使用的角度/电流PID及外部反馈指针保持零配置。
        config.motor_type = hardware.type;
        config.controller_param_init_config.speed_PID = hardware.speed_pi;
        // 在 PI 内部限幅前等效放大，保持抗积分饱和判定与最终电流指令一致。
        auto& pi = config.controller_param_init_config.speed_PID;
        pi.kp *= hardware.current_gain;
        pi.ki *= hardware.current_gain;
        pi.integral_min *= hardware.current_gain;
        pi.integral_max *= hardware.current_gain;
        auto& setting = config.controller_setting_init_config;
        setting.close_loop_type = SPEED_AND_CURRENT_LOOP; // MCU速度PI算电流指令，电调内部闭合电流环。
        setting.outer_loop_type = SPEED_LOOP; // 记录外层控制目标为速度，不要求车轮保持累计转角。
        // 驱动统一处理反馈和输出方向，应用层始终使用几何配置所定义的逻辑正轮速。
        setting.motor_reverse_flag = hardware.reverse ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
        setting.angle_feedback_source = MOTOR_FEED;
        setting.speed_feedback_source = MOTOR_FEED;
        setting.feedforward_flag = FEEDFORWARD_NONE; // 轮电流前馈由本任务写入 setting.current。
        config.can_init_config.can_handle = kChassisCanHandle;
        config.can_init_config.can_id = hardware.feedback_id; // 接收电机反馈ID；发送分组及槽位由DJI驱动解析。
        return config;
    }

    /** @brief 拨弹电机使用底盘板 FDCAN1 的 ID5，避免与四个底盘轮 ID1..4 冲突。 */
    DJI::Motor_Init_Config_s MakeFeederMotorConfig()
    {
        DJI::Motor_Init_Config_s config{};
        config.motor_type = DJI::M2006;
        config.controller_param_init_config.speed_PID = kFeederSpeedPid;
        config.controller_param_init_config.angle_PID = kFeederAnglePid;
        auto& setting = config.controller_setting_init_config;
        setting.close_loop_type = SPEED_AND_CURRENT_LOOP;
        setting.outer_loop_type = SPEED_AND_CURRENT_LOOP;
        setting.motor_reverse_flag = kFeederReverse ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
        setting.angle_feedback_source = MOTOR_FEED;
        setting.speed_feedback_source = MOTOR_FEED;
        setting.feedforward_flag = FEEDFORWARD_NONE;
        config.can_init_config.can_handle = kFeederCanHandle;
        config.can_init_config.can_id = kFeederFeedbackId;
        return config;
    }

    /** @brief 清四轮速度/PI状态及车体斜坡；本函数本身不向CAN发送停止帧。 */
    void StopWheels()
    {
        planner.Reset(); // 避免恢复输出时继续追逐停机前的车体目标。
        yawFollower.Reset();
        for (auto& wheel : wheels)
            DJI_Motor_Disable(wheel.motor); // 驱动允许空指针。
    }

    void StopFeeder()
    {
        feederController.Reset();
        DJI_Motor_Disable(feederMotor);
    }

    /**
     * @brief 在控制计算后保存单轮诊断快照，不是串口发送或消息中心发布函数。
     * @param index 已确认有效的FL/FR/BL/BR索引，调用方保证小于kWheelCount。
     * @param tick 本周期RTOS tick；不是毫秒时间戳。
     * @param dt 本周期实际秒数，用于观察调度抖动，不在这里替换异常值。
     */
    void PublishWheelControlSnapshot(unsigned index, uint32_t tick, float dt)
    {
        auto& wheel = wheels[index];
        if (wheel.motor == nullptr)
            return;
        chassis::WheelControlSnapshot snapshot{};
        const auto&                   motor = *wheel.motor;
        // 反馈由CAN中断更新，短临界区中复制，避免角速度/时间戳来自不同帧。
        // 电机控制状态由本底盘任务持有，下面的单位换算不需要长时间关闭中断。
        taskENTER_CRITICAL();
        const auto feedback       = motor.feedback;
        snapshot.control_sequence = wheel.snapshot.control_sequence + 1U; // 每次快照递增，允许uint32_t循环回绕。
        taskEXIT_CRITICAL();
        snapshot.control_tick     = tick;
        snapshot.control_dt_s     = dt;
        // 驱动内部为转子°/s；除以每轮实际减速比，向应用和遥测提供输出轴°/s。
        // gear_ratio必须在运行前确认非零，不能用未知减速比进行换算。
        snapshot.target_speed_dps = motor.enabled
                                        ? motor.motor_settings.speed / kChassisWheels[index].gear_ratio
                                        : 0.0F;
        snapshot.actual_speed_dps    = feedback.speed / kChassisWheels[index].gear_ratio;
        // 速度 PI 与电流前馈合成后的逻辑指令码，方向翻转与量化由驱动处理。
        snapshot.command_current_raw = motor.enabled ? motor.controller.speed_PID.Output() : 0.0F;
        snapshot.feedback_current_a  = feedback.current; // 已由驱动解码并统一反馈方向，单位A。
        snapshot.output_enabled      = motor.enabled;
        snapshot.feedback_seen       = feedback.angle_initialized;
        snapshot.feedback_tick       = feedback.last_update_tick;
        snapshot.tx_attempts         = motor.tx_enqueue_attempts;
        snapshot.tx_failures         = motor.tx_enqueue_failures;
        // 一次替换整个快照；读取接口使用同样的临界区保护，避免其他任务读到半更新状态。
        taskENTER_CRITICAL();
        wheel.snapshot = snapshot;
        taskEXIT_CRITICAL();
    }

    constexpr float kTwoPi = 6.283185307179586F;

    /** @brief Spin 模式的正弦相位；仅底盘任务访问。 */
    struct SpinOscillator
    {
        float phase{};
        bool  active{};
    };

    /**
     * @brief 按底盘模式生成 planner 输入。
     * @return true 表示该模式当前已实现；false 时调用方必须停机。
     * 只在安全、指令时效及在线轮条件通过后调用，不在停机期间累积控制状态。
     */
    bool ModeTargets(const chassis::Command& command, chassis::Mode               mode, float dt,
                     SpinOscillator&         spin, const chassis::YawFollowState& follow,
                     float chassisRateDps, float worldHeadingDeg, std::optional<float> gimbalRelativeDeg,
                     float& vx, float& vy, float& yaw)
    {
        vx = vy = yaw = 0.0F;
        if (mode != chassis::Mode::Spin)
            spin.active = false;
        if (mode != chassis::Mode::FollowGimbal)
            yawFollower.Reset();

        switch (mode)
        {
            case chassis::Mode::Disabled:
                return false;
            case chassis::Mode::NoFollow:
            case chassis::Mode::Direct:
                // Direct 复用直通速度接口，后续若需要独立限幅/坐标系再拆分。
                vx = static_cast<float>(command.com_vx_mmps) / 1000.0F;
                vy  = static_cast<float>(command.com_vy_mmps) / 1000.0F;
                yaw = static_cast<float>(command.com_yaw_ddps) / 10.0F;
                return true;
            case chassis::Mode::Spin:
                if (!spin.active)
                {
                    spin.phase  = 0.0F;
                    spin.active = true;
                }
                yaw        = kSpinBiasDps + kSpinAmplitudeDps * std::sin(spin.phase);
                spin.phase = std::fmod(spin.phase + kTwoPi * kSpinFrequencyHz * dt, kTwoPi);
                [[fallthrough]];
            case chassis::Mode::GimbalFrame:
            case chassis::Mode::WorldFrame:
            {
                const bool useWorldFrame = mode == chassis::Mode::WorldFrame;
                // Yaw 角度过期时，自旋只保留车身旋转。
                if (!useWorldFrame && !gimbalRelativeDeg)
                    return mode == chassis::Mode::Spin;
                const float frameToBodyDeg = useWorldFrame ? -worldHeadingDeg :
                    kChassisGimbalFrameYawSign * *gimbalRelativeDeg + kChassisGimbalFrameOffsetDeg;
                if (useWorldFrame)
                    yaw = static_cast<float>(command.com_yaw_ddps) / 10.0F;
                return chassis::GimbalToChassis(frameToBodyDeg,
                                                static_cast<float>(command.com_vx_mmps) / 1000.0F,
                                                static_cast<float>(command.com_vy_mmps) / 1000.0F, vx, vy);
            }
            case chassis::Mode::FollowGimbal:
            {
                const float relativeYaw = static_cast<float>(follow.relative_yaw_cdeg) / 100.0F;
                return chassis::GimbalToChassis(relativeYaw,
                                                static_cast<float>(command.com_vx_mmps) / 1000.0F,
                                                static_cast<float>(command.com_vy_mmps) / 1000.0F, vx, vy) &&
                       yawFollower.Update(kChassisFollowConfig, relativeYaw,
                                          static_cast<float>(follow.world_yaw_rate_ddps) / 10.0F,
                                          chassisRateDps, dt, yaw);
            }
            default:
                return false;
        }
    }

    /** @brief 同时采集轮轴角度和速度，返回本周期可继续闭环的轮位。 */
    chassis::WheelMask ReadWheelFeedback(uint32_t tick, std::array<float, chassis::kWheelCount>& wheelAngles,
                                        std::array<float, chassis::kWheelCount>& wheelRates)
    {
        chassis::WheelMask onlineWheels{};
        taskENTER_CRITICAL();
        for (unsigned i = 0; i < chassis::kWheelCount; ++i)
        {
            const auto* motor = wheels[i].motor;
            if (motor == nullptr)
                continue;
            const auto& feedback = motor->feedback;

            // angle_initialized在这里用作“收到首帧”标志，不表示底盘需要角度环。
            if (!feedback.angle_initialized || !std::isfinite(feedback.speed) || !std::isfinite(feedback.total_angle) ||
                !Fresh(tick, feedback.last_update_tick, kChassisFeedbackTimeoutMs))
                continue;
            wheelAngles[i] = feedback.total_angle / kChassisWheels[i].gear_ratio;
            wheelRates[i] = feedback.speed / kChassisWheels[i].gear_ratio;
            onlineWheels |= 1U << i;
        }
        taskEXIT_CRITICAL();
        return onlineWheels;
    }

    //获取拨弹盘反馈快照
    bool FeederFeedbackReady(uint32_t tick)
    {
        if (feederMotor == nullptr)
            return false;
        taskENTER_CRITICAL();
        const auto feedback = feederMotor->feedback;
        taskEXIT_CRITICAL();
        return feedback.angle_initialized && std::isfinite(feedback.speed) &&
               Fresh(tick, feedback.last_update_tick, kChassisFeedbackTimeoutMs);
    }

    /** @brief 周期执行：等截止时间 -> 取指令/安全条件 -> 四轮目标 -> PI/CAN -> 快照。 */
    void Task(void*)
    {
        uint32_t     lastTick = osKernelGetTickCount(); // 用实际两次采样时刻计算dt，不把标称周期当成实测值。
        uint32_t     wakeTick = lastTick;               // 绝对调度时间，与lastTick用途不同。
        bool         txFault  = false;                  // 底盘四轮 CAN1 入队失败或总线暂停时锁存。
        MotorCanRecovery motorCanRecovery{};
        MotorCanRecovery feederCanRecovery{};
        // Task只会在四轮注册完成后创建，故这里取得的是有效指针，不是启动时复制的四个nullptr。
        DJI_Motor_s* wheelMotors[chassis::kWheelCount]{};
        for (unsigned i = 0; i < chassis::kWheelCount; ++i)
            wheelMotors[i] = wheels[i].motor;

        chassis::Command        lastCommand{};
        chassis::SafetyState    lastSafety{};
        chassis::YawFollowState lastFollow{};
        feeder::Command         lastFeederCommand{};
        SpinOscillator          spin{};
        uint32_t                lastCommandTick = 0U;
        uint32_t                lastSafetyTick  = 0U;
        bool                    commandSeen     = false;
        bool                    safetySeen      = false;
        uint32_t                lastFollowTick{}, chassisImuEpoch{};
        bool                    followSeen{};
        bool                    feederCommandSeen{};
        uint32_t                lastFeederCommandTick{};
        chassis::Mode           previousMode = chassis::Mode::Disabled;
        std::array<float, chassis::kWheelCount> previousWheelAngles{};
        chassis::WheelMask previousOnlineWheels{};
        float worldHeadingDeg = 0.0F;
        uint16_t yawOdometryEpoch = 0U;

        for (;;)
        {
            // 绝对调度；若工作已跨过截止时间，重新对齐，避免连续补跑。
            wakeTick                  += periodTicks;
            // 无符号差转有符号用于判断截止时间是否已到，前提是周期/时间差在半个计数范围内。
            const uint32_t beforeWait = osKernelGetTickCount();
            if (static_cast<int32_t>(wakeTick - beforeWait) <= 0)
                wakeTick = beforeWait + periodTicks;
            const bool     waited = osDelayUntil(wakeTick) == osOK;
            const uint32_t now    = osKernelGetTickCount();
            // tick差先用无符号整数求出，再转float秒；1kHz下1 tick为0.001秒。
            // 不能用整数秒，否则毫秒周期会被截断成0，PI积分和加速度计算失效。
            const float    dt     =
                static_cast<float>(now - lastTick) /
                static_cast<float>(osKernelGetTickFreq());
            lastTick = now;

            const bool timingValid = waited && std::isfinite(dt) && dt > 0.0F && dt <= kChassisMaxDtS; //时间可信性

            chassis::Command command{};
            //更新命令值
            if (commandSubscriber != nullptr && SubGetMessageWithTick(commandSubscriber, &command, &lastCommandTick) !=
                0U)
            {
                lastCommand = command;
                commandSeen = true;
            }
            chassis::SafetyState safety{};
            if (safetySubscriber != nullptr && SubGetMessageWithTick(safetySubscriber, &safety, &lastSafetyTick) != 0U)
            {
                lastSafety = safety;
                safetySeen = true;
            }
            chassis::YawFollowState follow{};
            if (followSubscriber != nullptr && SubGetMessageWithTick(followSubscriber, &follow, &lastFollowTick) != 0U)
            {
                lastFollow = follow;
                followSeen = true;
            }
            feeder::Command feederCommand{};
            if (feederCommandSubscriber != nullptr &&
                SubGetMessageWithTick(feederCommandSubscriber, &feederCommand, &lastFeederCommandTick) != 0U)
            {
                lastFeederCommand = feederCommand;
                feederCommandSeen = true;
            }
            imu::examen::EulerSample attitude{};
            imu::examen::AngularRateSample angularRate{};
            const bool attitudeAvailable = imu::examen::LatestEuler(attitude);
            const bool angularRateAvailable = imu::examen::LatestAngularRate(angularRate);
            const uint32_t feedbackNow = osKernelGetTickCount();
            if (angularRateAvailable)
                chassis::PublishExternalMotionSample({
                    .yaw_rate_dps = angularRate.body_dps[2], .sample_tick = angularRate.tick,
                });

            const bool localHeadingReady = attitudeAvailable && angularRateAvailable &&
                                           std::fabs(attitude.pitch_deg) < 85.0F &&
                                           Fresh(feedbackNow, attitude.tick, kChassisFollowImuTimeoutMs) &&
                                           Fresh(feedbackNow, angularRate.tick, kChassisFollowImuTimeoutMs);
            float chassisHeadingRateDps = 0.0F;
            if (localHeadingReady && static_cast<chassis::Mode>(lastCommand.mode) == chassis::Mode::FollowGimbal)
            {
                // ZYX：将车体系陀螺角速度转换为世界航向导数。
                constexpr float kDegToRad = 0.017453292519943295F;
                const float roll = attitude.roll_deg * kDegToRad;
                const float pitch = attitude.pitch_deg * kDegToRad;
                chassisHeadingRateDps = (std::sin(roll) * angularRate.body_dps[1] +
                                         std::cos(roll) * angularRate.body_dps[2]) / std::cos(pitch);
            }

            const bool commandFresh = commandSeen &&
                                      Fresh(feedbackNow, lastCommandTick, chassis::kCommandTimeoutMs);
            const bool safetyFresh = safetySeen &&
                                     Fresh(feedbackNow, lastSafetyTick, chassis::kSafetyTimeoutMs);
            constexpr std::uint16_t kRequiredSafety =
                chassis::kSafetyOutputEnabled | chassis::kSafetyRcOnline | chassis::kSafetyRunRequested;
            constexpr std::uint16_t kForbiddenSafety =
                chassis::kSafetyEStopped | chassis::kSafetySwitchDown;
            const bool safetyAllows = safetyFresh &&
                                      (lastSafety.flags & kRequiredSafety) == kRequiredSafety &&
                                      (lastSafety.flags & kForbiddenSafety) == 0U;
            const bool feederCommandFresh = feederCommandSeen &&
                                            Fresh(feedbackNow, lastFeederCommandTick, feeder::kCommandTimeoutMs);
            constexpr std::uint16_t kFeederRequiredSafety =
                chassis::kSafetyOutputEnabled | chassis::kSafetyRcOnline;
            const bool feederSafetyAllows = safetyFresh &&
                                            (lastSafety.flags & kFeederRequiredSafety) == kFeederRequiredSafety &&
                                            (lastSafety.flags & kForbiddenSafety) == 0U;

            // CAN 恢复后须先释放运行请求再进入，避免持续置位的旧请求让电机续转。
            const bool motorCanReady = motorCanRecovery.Poll(kChassisCanHandle, now);
            const bool feederCanReady = (kFeederCanHandle == kChassisCanHandle)
                                            ? motorCanReady
                                            : feederCanRecovery.Poll(kFeederCanHandle, now);
            if (!motorCanReady)
                txFault = true;
            else if (safetyFresh && !(lastSafety.flags & chassis::kSafetyRunRequested))
                txFault = false;

            float      vx          = 0.0F, vy = 0.0F, yaw = 0.0F;
            float straightWeight = 0.0F;
            const auto commandMode = static_cast<chassis::Mode>(lastCommand.mode);
            const bool gimbalAngleFollow = !kChassisWheelTestEnabled && commandMode == chassis::Mode::GimbalFrame;
            const bool spinMode = commandMode == chassis::Mode::Spin;
            const bool translationIdle = lastCommand.com_vx_mmps == 0 && lastCommand.com_vy_mmps == 0;
            if (commandMode != previousMode)
            {
                StopWheels();
                spin.active  = false;
                previousMode = commandMode;
            }
            std::array<float, chassis::kWheelCount> wheelAngles{}, wheelRates{};
            const chassis::WheelMask onlineWheels = ReadWheelFeedback(feedbackNow, wheelAngles, wheelRates);
            bool allowed = timingValid && commandFresh && safetyAllows && !txFault && onlineWheels != 0U;
            if constexpr (kChassisWheelTestEnabled)
                allowed = allowed && (commandMode == chassis::Mode::GimbalFrame || commandMode == chassis::Mode::WorldFrame);
            else
            {
                const auto followAge = angleMath::AgeMs(feedbackNow, lastFollowTick, osKernelGetTickFreq());
                std::optional<float> gimbalRelativeDeg;
                const auto* yawReference = translationIdle && followSeen &&
                    chassis::YawEncoderFeedbackFresh(lastFollow, followAge) ? &lastFollow : nullptr;
                float relativeDeg = 0.0F;
                if ((gimbalAngleFollow || spinMode) && ReadDirectYaw(relativeDeg, yawReference))
                    gimbalRelativeDeg = relativeDeg;
                bool followReady = followSeen && chassis::FollowFeedbackFresh(lastFollow, followAge) && localHeadingReady;
                if (attitudeAvailable && attitude.reference_epoch != chassisImuEpoch)
                {
                    chassisImuEpoch = attitude.reference_epoch;
                    if (commandMode == chassis::Mode::FollowGimbal)
                    {
                        followReady = false; // 参考系重建时撤输出一周期，并从零重新建立斜坡。
                        StopWheels();
                    }
                }

                // 只用连续在线的轮子积分，重新上线的轮子从本次反馈重新取基准。
                const bool worldHeadingReady = planner.CanEstimateYaw(onlineWheels);
                if (worldHeadingReady)
                {
                    auto wheelDelta = wheelAngles;
                    for (unsigned i = 0; i < chassis::kWheelCount; ++i)
                        wheelDelta[i] -= previousWheelAngles[i];
                    float yawDeltaDeg = 0.0F;
                    if (planner.EstimateYawDelta(wheelDelta, yawDeltaDeg, onlineWheels & previousOnlineWheels))
                        worldHeadingDeg = angleMath::Wrap180(worldHeadingDeg + yawDeltaDeg);
                    else if (++yawOdometryEpoch == 0U)
                        ++yawOdometryEpoch;
                }
                previousWheelAngles = wheelAngles;
                previousOnlineWheels = onlineWheels;
                // 里程计不可用时保留末次航向，向上板发送无效标记。
                PublishYawOdometry(worldHeadingDeg, worldHeadingReady ? yawOdometryEpoch : 0U,
                                   feedbackNow, osKernelGetTickFreq());

                // 命令、模式、转发安全状态、本板反馈和发送状态分别检查。
                allowed = allowed && (commandMode != chassis::Mode::FollowGimbal || followReady);
                if (allowed)
                {
                    allowed = ModeTargets(lastCommand, commandMode, dt, spin, lastFollow,
                                          chassisHeadingRateDps, worldHeadingDeg, gimbalRelativeDeg, vx, vy, yaw);
                    const bool headingTargetFresh = followSeen && lastFollow.version == chassis::kYawFollowVersion &&
                        static_cast<uint32_t>(followAge) + chassis::kYawFollowTransportMarginMs <
                        chassis::kYawFollowEncoderTimeoutMs;
                    float measuredYawRateDps{};
                    const bool wheelRateReady = allowed && !spinMode &&
                        planner.EstimateYawRate(wheelRates, measuredYawRateDps, onlineWheels);
                    if (allowed && gimbalAngleFollow && followSeen &&
                        inertialFollow.Update(lastFollow, followAge, kChassisGimbalFrameYawSign,
                                              kChassisGimbalFrameOffsetDeg, kChassisFollowConfig, dt,
                                              wheelRateReady && onlineWheels == chassis::kAllWheelsMask,
                                              measuredYawRateDps))
                    {
                        yaw = inertialFollow.yaw_request_dps;
                        planner.ReframeTranslation(inertialFollow.rate_dps * dt);
                    }
                    else if (allowed && gimbalAngleFollow && worldHeadingReady && headingTargetFresh &&
                        chassis::HeadingTargetMatchesOdometry(lastFollow, yawOdometryEpoch))
                    {
                        const float targetDeg = static_cast<float>(lastFollow.target_world_yaw_cdeg) / 100.0F;
                        yaw = chassis::HeadingFollowRate(kChassisFollowConfig, targetDeg, worldHeadingDeg,
                                                         measuredYawRateDps);
                    }
                    if (allowed && !spinMode)
                    {
                        const bool inertial = gimbalAngleFollow && followSeen && inertialFollow.valid;
                        const float rate = inertial ? inertialFollow.rate_dps : measuredYawRateDps;
                        const float slipScale = inertial ? inertialFollow.translation_scale : 1.0F;
                        if (wheelRateReady && onlineWheels == chassis::kAllWheelsMask && slipScale == 1.0F)
                            straightWeight = chassis::StraightWeight(yaw, rate);
                        const float peak = kChassisMotionLimits.max_translation_mps *
                            (chassis::kNormalScale + straightWeight * (chassis::kStraightScale - chassis::kNormalScale));
                        const float scale = slipScale * peak / std::max(peak, std::hypot(vx, vy));
                        vx *= scale;
                        vy *= scale;
                    }
                }

                if constexpr (kChassisYawRateCorrectionKp > 0.0F)
                {
                    // 跟随模式已有航向控制器，自旋保持自身的速度曲线。
                    if (allowed && (commandMode == chassis::Mode::NoFollow || commandMode == chassis::Mode::Direct) &&
                        (vx != 0.0F || vy != 0.0F || yaw != 0.0F))
                    {
                        chassis::ExternalMotionSample motion{};
                        if (chassis::GetExternalMotionSample(motion))
                        {
                            const float correction = kChassisYawRateCorrectionKp * (yaw - motion.yaw_rate_dps);
                            yaw += std::clamp(correction, -kChassisMaxYawRateCorrectionDps,
                                              kChassisMaxYawRateCorrectionDps);
                        }
                    }
                }
            }

            // 云台跟随始终推进偏航斜坡，航向目标暂时失效时也按斜坡减速。
            if (!allowed || !gimbalAngleFollow || !followSeen)
                inertialFollow = {};
            bool braking = allowed && translationIdle && !spinMode && !gimbalAngleFollow &&
                           (kChassisWheelTestEnabled || lastCommand.com_yaw_ddps == 0);
            std::array<float, chassis::kWheelCount> target{};
            if (braking)
            {
                planner.Reset();
                yawFollower.Reset();
            }
            else if (allowed)
            {
                if constexpr (kChassisWheelTestEnabled)
                    target = chassis::CardinalWheelTargets(lastCommand.com_vx_mmps, lastCommand.com_vy_mmps,
                                                           kChassisWheelTestSpeedDps);
                else
                {
                    if ((gimbalAngleFollow && translationIdle) || (spinMode && vx == 0.0F && vy == 0.0F))
                        planner.ResetTranslation();
                    allowed = planner.Update(vx, vy, yaw, dt, target, straightWeight);
                    // 跟随斜坡走到零速后，再进入静止时的轮速 PI 复位。
                    braking = allowed && gimbalAngleFollow && translationIdle && yaw == 0.0F &&
                              std::all_of(target.begin(), target.end(), [](float speed) { return speed == 0.0F; });
                }
            }
            if (!allowed)
            {
                StopWheels();
                spin.active = false;
            }
            else
            {
                for (unsigned i = 0; i < chassis::kWheelCount; ++i)
                {
                    auto& motor = *wheelMotors[i];
                    if ((onlineWheels & (1U << i)) == 0U)
                    {
                        if (motor.enabled)
                            DJI_Motor_Disable(&motor);
                        continue;
                    }
                    if (!motor.enabled)
                        DJI_Motor_Enable(&motor); // 每周期都Enable会反复清积分，所以只在状态切换时调用。
                    else if (braking)
                        motor.controller.speed_PID.Reset(); // 零速保持时不累计积分，以免停稳后反向回拖。
                    motor.motor_settings.speed   = target[i] * kChassisWheels[i].gear_ratio; // 输出轴°/s转为转子°/s。
                    const bool useCurrentFeedforward = kChassisWheels[i].type == DJI::M3508 &&
                        std::fabs(target[i]) > kChassisWheelCurrentFeedforwardMinDps;
                    motor.motor_settings.current = useCurrentFeedforward
                        ? std::copysign(kChassisWheelCurrentFeedforwardA * kC620CurrentCommandPerAmp *
                                            kChassisWheels[i].current_gain, target[i])
                        : 0.0F;
                }
            }
            if (feederMotor != nullptr)
            {
                taskENTER_CRITICAL();
                const auto feedback = feederMotor->feedback;
                taskEXIT_CRITICAL();
                const feeder::Feedback feederFeedback{
                    .speed_dps   = feedback.speed,
                    .angle_deg   = feedback.total_angle,
                    .current_raw = feedback.raw_current,
                    .angle_epoch = feedback.angle_epoch,
                };
                const auto feederOutput = feederController.Update(
                    feederCommandFresh ? lastFeederCommand.trigger : feeder::Trigger::Stop,
                    timingValid && feederCanReady && feederSafetyAllows && feederCommandFresh &&
                        FeederFeedbackReady(feedbackNow),
                    feederFeedback, now, timingValid ? dt : kChassisControlPeriodS);
                feederMotor->motor_settings.close_loop_type = feederOutput.position_mode
                                                                  ? ANGLE_AND_SPEED_LOOP
                                                                  : SPEED_AND_CURRENT_LOOP;
                feederMotor->motor_settings.outer_loop_type = feederMotor->motor_settings.close_loop_type;
                feederMotor->motor_settings.speed           = feederOutput.speed_dps;
                feederMotor->motor_settings.angle           = feederOutput.angle_deg;
                feederMotor->motor_settings.angle_epoch     = feederFeedback.angle_epoch;
                if (feederOutput.enabled)
                {
                    if (!feederMotor->enabled)
                        DJI_Motor_Enable(feederMotor);
                }
                else if (feederMotor->enabled)
                    DJI_Motor_Disable(feederMotor);
            }
            const float controlDt = timingValid ? dt : kChassisControlPeriodS;
            constexpr bool kSharedFeederBus = (kFeederCanHandle == kChassisCanHandle);
            if (motorCanReady)
            {
                uint32_t failures[chassis::kWheelCount]{};
                for (unsigned i = 0; i < chassis::kWheelCount; ++i)
                    failures[i] = wheelMotors[i]->tx_enqueue_failures;
                const uint32_t feederFailuresBefore =
                    (kSharedFeederBus && feederMotor != nullptr) ? feederMotor->tx_enqueue_failures : 0U;

                if constexpr (kSharedFeederBus)
                {
                    DJI_Motor_s* allMotors[chassis::kWheelCount + 1U]{};
                    for (unsigned i = 0; i < chassis::kWheelCount; ++i)
                        allMotors[i] = wheelMotors[i];
                    allMotors[chassis::kWheelCount] = feederMotor;
                    const unsigned count = chassis::kWheelCount + (feederMotor != nullptr ? 1U : 0U);
                    DJI_Motor_Control(allMotors, count, controlDt);
                }
                else
                {
                    DJI_Motor_Control(wheelMotors, chassis::kWheelCount, controlDt);
                }

                bool wheelEnqueueFailed = false;
                for (unsigned i = 0; i < chassis::kWheelCount; ++i)
                    wheelEnqueueFailed |= wheelMotors[i]->tx_enqueue_failures != failures[i];

                if (wheelEnqueueFailed)
                {
                    txFault = true;
                    StopWheels();
                    if constexpr (kSharedFeederBus)
                        StopFeeder();
                    DJI_Motor_Control(wheelMotors, chassis::kWheelCount, kChassisControlPeriodS);
                }
                else if (kSharedFeederBus && feederMotor != nullptr &&
                         feederMotor->tx_enqueue_failures != feederFailuresBefore)
                {
                    StopFeeder();
                }
            }
            if (!kSharedFeederBus && feederCanReady && feederMotor != nullptr)
            {
                const uint32_t feederFailuresBefore = feederMotor->tx_enqueue_failures;
                DJI_Motor_Control(&feederMotor, 1U, controlDt);
                if (feederMotor->tx_enqueue_failures != feederFailuresBefore)
                {
                    static bool feederFaultReported = false;
                    if (!feederFaultReported)
                    {
                        feederFaultReported = true;
                        LOGERROR("[chassis] feeder can tx enqueue failed (bus CAN3, can_id=%#lx); feeder stopped, chassis unaffected",
                                 static_cast<unsigned long>(kFeederFeedbackId));
                    }
                    StopFeeder();
                }
            }
            // 放在PI与发送之后，快照才能包含本周期输出和入队计数；四轮共享本周期时间标记。
            for (unsigned i = 0; i < chassis::kWheelCount; ++i)
                PublishWheelControlSnapshot(i, now, dt);
            if (!waited)
                osDelay(periodTicks); // 正周期时用于让出CPU；periodTicks仍为0时不能保证有效等待。
        }
    }


    bool ValidateConfiguration()
    {
        if (!kChassisFollowConfig.IsValid())
            return false;
        if (!chassis::ControlPeriodTicks(kChassisControlPeriodS, osKernelGetTickFreq(), periodTicks))
            return false;
        for (float sign : {kChassisForwardSign, kChassisLeftSign, kChassisYawSign})
            if (sign != 1.0F && sign != -1.0F)
                return false;
        for (unsigned i = 0; i < chassis::kWheelCount; ++i)
        {
            const auto& hardware = kChassisWheels[i];
            const auto& speedPi = hardware.speed_pi;
            PIDInstance pi;
            if (!pi.Configure(speedPi) || speedPi.kd != 0.0F || speedPi.kp <= 0.0F || speedPi.ki < 0.0F)
            {
                LOGERROR("[chassis] wheel %u has invalid speed PI", i);
                return false;
            }
            if ((hardware.type != DJI::M3508 && hardware.type != DJI::M2006) ||
                hardware.feedback_id < 0x201U || hardware.feedback_id > 0x208U ||
                !std::isfinite(hardware.current_gain) || hardware.current_gain <= 0.0F ||
                !std::isfinite(hardware.gear_ratio) || hardware.gear_ratio <= 0.0F)
                return false;
            if constexpr (kChassisWheelTestEnabled)
            {
                if (!(kChassisWheelTestSpeedDps <= kChassisGeometry[i].max_output_speed_dps))
                    return false;
            }
            const float peakRotorSpeed = hardware.gear_ratio * kChassisGeometry[i].max_output_speed_dps;
            if (!std::isfinite(peakRotorSpeed) || peakRotorSpeed > std::numeric_limits<int16_t>::max() * 6.0F)
                return false;
            const float commandLimit = hardware.type == DJI::M3508 ? 16384.0F : 10000.0F;
            if (speedPi.output_max > commandLimit || speedPi.output_min < -commandLimit)
                return false;
            for (unsigned j = 0; j < i; ++j)
                if (hardware.feedback_id == kChassisWheels[j].feedback_id)
                    return false;
        }
        if constexpr (kChassisWheelTestEnabled)
            return true;
        else
            return planner.Configure(kChassisGeometry, kChassisMotionLimits);
    }
}

bool chassis::Init()
{
    if (taskHandle != nullptr)
        return true; // 幂等：任务已创建时直接成功，不重复注册或创建任务。
    // 必须在RTOS初始化完成、调度器启动前调用；注册失败后也不自动重试，避免重复占用静态池。
    if (registrationAttempted || osKernelGetState() != osKernelReady)
        return false;
    // 注册电机前验证调度、运动学和控制参数。
    if (!ValidateConfiguration())
    {
        LOGERROR("[chassis] hardware/configuration incomplete; no motors registered");
        return false;
    }
    registrationAttempted = true; // 在首次注册前置位，后续任何部分失败均不允许重复尝试。
    if constexpr (InfantryInitialization::ENABLE_INTERBOARD)
    {
        // RegisterRxTopic 要求 interboard::Start() 已成功且调度器尚未启动；
        // 长度必须与发送侧共享的 chassis::Command 完全一致。
        if (!interboard::RegisterRxTopic(kCommandTopicId, kCommandTopicName,
                                         sizeof(Command)))
        {
            LOGERROR("[chassis] command RX topic registration failed");
            return false;
        }
        commandSubscriber = SubRegister(kCommandTopicName, sizeof(Command));
        if (commandSubscriber == nullptr)
        {
            LOGERROR("[chassis] command subscriber registration failed");
            return false;
        }
        if (!interboard::RegisterRxTopic(kSafetyTopicId, kSafetyTopicName, sizeof(SafetyState)))
        {
            LOGERROR("[chassis] safety RX topic registration failed");
            return false;
        }
        safetySubscriber = SubRegister(kSafetyTopicName, sizeof(SafetyState));
        if (!interboard::RegisterRxTopic(kYawFollowTopicId, kYawFollowTopicName,
                                         sizeof(YawFollowState), kYawFollowRxMaxAgeMs))
        {
            LOGERROR("[chassis] yaw follow RX topic registration failed");
            return false;
        }
        followSubscriber = SubRegister(kYawFollowTopicName, sizeof(YawFollowState));
        if (followSubscriber == nullptr)
            return false;
        if constexpr (!kChassisWheelTestEnabled)
        {
            MIT_Init_Config_s yawConfig{};
            yawConfig.can_init_config.can_handle = &hfdcan2;
            yawConfig.can_init_config.can_id = kYawMotorFeedbackId;
            yawConfig.can_init_config.master_id = kYawMotorMasterId;
            yawConfig.can_init_config.use_fifo = canConfig::fifo::CAN_RX_FIF1;
            yawConfig.protocol_limits = LimitsFor(dm4310);
            yawConfig.motor_reverse_flag = kYawMotorReverse ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
            yawConfig.feedback_only = true;
            yawEncoderMonitor = MITMotorInit(&yawConfig);
            if (yawEncoderMonitor == nullptr)
                LOGERROR("[chassis] direct yaw CAN2 feedback registration failed");

            if (!interboard::RegisterTxTopic(kYawOdometryTopicId, kYawOdometryTopicName,
                                            sizeof(YawOdometry), kYawFollowTxMaxAgeMs))
                return false;
            yawOdometryPublisher = PubRegister(kYawOdometryTopicName, sizeof(YawOdometry));
            if (yawOdometryPublisher == nullptr)
                return false;
        }
        if (!interboard::RegisterRxTopic(feeder::kCommandTopicId, feeder::kCommandTopicName,
                                         sizeof(feeder::Command), feeder::kCommandTimeoutMs))
        {
            LOGERROR("[chassis] feeder command RX topic registration failed");
            return false;
        }
        feederCommandSubscriber = SubRegister(feeder::kCommandTopicName, sizeof(feeder::Command));
        if (feederCommandSubscriber == nullptr)
            return false;
        if (safetySubscriber == nullptr)
        {
            LOGERROR("[chassis] safety subscriber registration failed");
            return false;
        }
    }
    for (unsigned i = 0; i < kWheelCount; ++i)
    {
        // 先为每轮生成独立配置，再交给驱动注册；成功返回的电机实例初始保持禁用。
        wheels[i].motor = DJI_Motor_Init(MakeChassisMotorConfig(kChassisWheels[i]));
        if (wheels[i].motor == nullptr)
        {
            StopWheels();
            LOGERROR("[chassis] wheel %u registration failed; task not created", i);
            return false; // 驱动池无注销接口，不重试以免重复占用。
        }
    }
    feederMotor = DJI_Motor_Init(MakeFeederMotorConfig());
    if (feederMotor == nullptr)
    {
        // 拨弹盘故障不应连带四轮：底盘仍有行进能力，降级为"无拨弹"继续创建任务。
        // 注册失败的常见原因：CAN3 上该 ID 已被占用、控制器非 CLASSIC、或总线未就绪。
        LOGERROR("[chassis] feeder motor registration failed (can_id=%#lx); chassis continues without feeder",
                 static_cast<unsigned long>(kFeederFeedbackId));
    }
    taskHandle = osThreadNew(Task, nullptr, &taskAttrs); // 四轮全部注册成功后，才创建拥有它们的控制任务。
    if (taskHandle == nullptr)
    {
        StopWheels();
        StopFeeder();
        LOGERROR("[chassis] task creation failed; motors remain disabled");
        return false;
    }
    return true;
}

void chassis::PublishExternalMotionSample(const ExternalMotionSample& sample)
{
    auto checked = sample;
    const bool rateValid = std::isfinite(checked.yaw_rate_dps);
    checked.planar_accel_valid = checked.planar_accel_valid && std::isfinite(checked.accel_x_mps2) &&
                                 std::isfinite(checked.accel_y_mps2);
    if (!checked.planar_accel_valid)
        checked.accel_x_mps2 = checked.accel_y_mps2 = 0.0F;

    taskENTER_CRITICAL();
    externalMotion = rateValid ? checked : ExternalMotionSample{};
    externalMotionSeen = rateValid;
    taskEXIT_CRITICAL();
}

bool chassis::GetExternalMotionSample(ExternalMotionSample& output)
{
    taskENTER_CRITICAL();
    const auto sample = externalMotion;
    const bool seen = externalMotionSeen;
    taskEXIT_CRITICAL();

    const bool fresh = seen && Fresh(osKernelGetTickCount(), sample.sample_tick, kChassisExternalMotionTimeoutMs);
    output = fresh ? sample : ExternalMotionSample{};
    return fresh;
}

chassis::WheelControlSnapshot chassis::GetWheelControlSnapshot(Wheel wheel)
{
    const auto index = static_cast<unsigned>(wheel);
    if (index >= kWheelCount)
        return {}; // 非法枚举值返回全零结构，不访问越界数组。
    // 返回值拷贝，不暴露内部快照地址；读取与写入使用相同临界区，保证快照整体一致。
    taskENTER_CRITICAL();
    const auto snapshot = wheels[index].snapshot;
    taskEXIT_CRITICAL();
    return snapshot;
}

serialTasks::ChassisSnapshot chassis::GetTelemetrySnapshot()
{
    serialTasks::ChassisSnapshot snapshot{};
    constexpr Wheel              kTelemetryOrder[kWheelCount]{
        Wheel::FrontLeft, Wheel::FrontRight, Wheel::BackLeft, Wheel::BackRight,
    };
    for (unsigned i = 0; i < kWheelCount; ++i)
    {
        const WheelControlSnapshot wheel      = GetWheelControlSnapshot(kTelemetryOrder[i]);
        snapshot.wheels[i].target_speed_dps   = wheel.target_speed_dps;
        snapshot.wheels[i].actual_speed_dps   = wheel.actual_speed_dps;
        snapshot.wheels[i].feedback_current_a = wheel.feedback_current_a;
    }
    return snapshot;
}
