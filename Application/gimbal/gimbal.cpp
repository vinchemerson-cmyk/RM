/**
 * @file gimbal.cpp
 * @brief 用右摇杆控制云台 yaw/pitch 两轴 DM 电机的 MIT 转矩目标。
 *
 * 控制管线 (GimbalTask, 周期约 1ms):
 *   1. 计算 dt 并检查遥控、安全和反馈时效；异常时停止输出并复位目标。
 *   2. yaw 用编码器或 EXAMEN 闭环；过障平台用 EXAMEN 对地俯仰修正 pitch 目标；LQI 计算转矩 (N·m)。
 *   3. DMMotorSetMITTorque() 设置目标，DMMotorTask() 按 DM 协议定时发送。
 *   4. MIT 的 Kp/Kd 均为零，位置/速度闭环由应用层 LQI 完成。
 *
 * 线程模型:
 *   - 本任务是 MIT 目标引用的唯一写者;
 *   - DM 反馈由 FDCAN 中断更新，读取时用临界区复制后转换单位;
 *   - 驱动负责检查反馈超时和电机故障，故障后必须显式重新使能。
 */

#include "gimbal.h"

#include <algorithm>
#include <cmath>
#include <optional>

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "main.h"
#include "task.h"
#include "../../Modules/algorithm/LQI/lqi_controller.h"
#include "log/bsp_log.h"
#include "rc/rc.h"
#include "safety/safety.h"

#include "GimbalConfig.hpp"
#include "remote_command.h"
#include "RobotCommand.hpp"
#include "RobotConfig.hpp"
#include "AimPitchSysId.hpp"
#include "SineTracking.hpp"
#include "YawSineSysId.hpp"
#include "platform_pitch.h"
#include "yaw_control.h"
#include "algorithm/LADRC/ladrc.h"
#include "chassis/ChassisConfig.h"
#include "communication/interboard.h"
#include "communication/vision_task.h"
#include "imu/ExamenPitch.h"
#include "message_center/message_center.h"
#include "motor/target.h"
#include "motor/dm/dmmotor.h"
#include "shoot/shoot.h"
#include "shoot/feeder_request.h"

gimbal::sysid::Config aimSysIdConfig{
    .use_ladrc             = kAimPitchUseLadrcByDefault ? 1U : 0U,
    .omega_c_rad_s         = kAimPitchLadrcOmegaCRadS,
    .omega_o_rad_s         = kAimPitchLadrcOmegaORadS,
    .b0                    = kAimPitchLadrcB0,
    .disturbance_limit     = kAimPitchLadrcDisturbanceLimit,
    .td_max_speed_dps      = kAimPitchLadrcTdMaxSpeedDps,
    .td_max_accel_dps2     = kAimPitchLadrcTdMaxAccelDps2,
    .mit_kd                = kAimPitchLadrcMitKd,
    .gravity_horizontal_nm = kAimPitchHorizontalTorqueNm,
    .gravity_level_deg     = kAimPitchLevelImuDeg,
    .gravity_sine_nm       = kAimPitchGravitySineTorqueNm,
    .sine_motor_per_imu    = kAimPitchMotorDegPerImuDeg,
};
gimbal::sysid::Status aimSysIdStatus{};
__attribute__((section(".axi_bss"), aligned(32)))
gimbal::sysid::Sample aimSysIdTrace[gimbal::sysid::kTraceCapacity]{};

gimbal::yaw_sysid::Config yawSysIdConfig{};
gimbal::yaw_sysid::Status yawSysIdStatus{};
__attribute__((section(".axi_bss"), aligned(32)))
gimbal::yaw_sysid::Sample yawSysIdTrace[gimbal::yaw_sysid::kTraceCapacity]{};

namespace
{
    osThreadId_t taskHandle = nullptr;

    Publisher_t* chassisCommandPublisher = nullptr;
    Publisher_t* chassisSafetyPublisher  = nullptr;
    Publisher_t* feederCommandPublisher  = nullptr;
    Publisher_t* yawFollowPublisher      = nullptr;
    Subscriber_t* yawOdometrySubscriber   = nullptr;
    chassis::YawOdometry yawOdometry{};
    uint32_t yawOdometryTick{};
    uint16_t     chassisCommandSequence  = 0U;
    uint16_t     chassisSafetySequence   = 0U;
    uint16_t     yawFollowSequence       = 0U;
    uint32_t     lastChassisPublishTick  = 0U;

    shoot::FeederRequest feederRequest{};

    /** @brief 与底盘原有摇杆映射一致的连续死区。 */
    float CommandDeadband(float stick)
    {
        if (std::fabs(stick) <= kChassisStickDeadband)
            return 0.0F;
        return std::copysign((std::fabs(stick) - kChassisStickDeadband) /
                             (1.0F - kChassisStickDeadband), stick);
    }

    /** @brief 物理量转 16 位定点，饱和而不是回绕。 */
    std::int16_t QuantizeCommand(float value, float scale)
    {
        const long scaled = std::lround(static_cast<double>(value) * scale);
        return static_cast<std::int16_t>(std::clamp(scaled, -32768L, 32767L));
    }

    DMMotorInstance* yawMotor          = nullptr;
    DMMotorInstance* aimpitchMotor     = nullptr;
    DMMotorInstance* foldingpitchMotor = nullptr;

    //单轴反馈数据结构体
    struct AxisFeedback
    {
        uint16_t raw_angle{};         //原始角度值
        float    total_angle_deg{};   //总角度
        float    speed_dps{};         //速度
        float    torque_nm{};         //扭矩
        uint32_t angle_epoch{};       //角度版本
        uint32_t last_update_tick{};  //上次更新时刻
        bool     angle_initialized{}; //角度初始化标志
        uint8_t  state{};
    };

    /** @brief 角度目标在失联或重新使能时会同步到当前反馈。 */
    gimbal::InertialYawTarget yawPositionTarget{};
    struct YawAttitude : imu::examen::EulerSample
    {
        bool heading_valid{};
        bool using_gyro_rate{};
    };
    YawAttitude                    yawControlAttitude{};
    gimbal::InertialYawRateResolver yawRateResolver{};
    gimbal::YawFeedbackSource yawFeedbackSource{gimbal::YawFeedbackSource::MotorEncoder};
    uint32_t                  yawReferenceEpoch{};
    uint16_t                  yawOdometryEpoch{};
    uint16_t                  yawFollowOdometryEpoch{};
    float                     yawFollowTargetDeg{};
    gimbal::WorldYaw          yawWorldFeedback{};
    bool                      yawStabilizing{}, yawControlRequested{}, yawFaultLatched{};
    bool                      yawManualStickActive{};
    MotorAngleTarget          aim_pitchTarget{};     //aimpitch的目标
    MotorAngleTarget          folding_pitchTarget{}; //foldingpitch的目标
    gimbal::PlatformPitchTarget    platformPitchTarget{};
    gimbal::UnfoldedPitchReference aimUnfoldedReference{};
    gimbal::FoldAlignment          foldAlignment{};
    inline constexpr gimbal::UnfoldedAngleLimitConfig kAimPitchUnfoldedLimitCfg{
        .enabled = kAimPitchUnfoldedLimitsEnabled,
        .min_deg = kAimPitchUnfoldedMinDeg,
        .max_deg = kAimPitchUnfoldedMaxDeg,
    };

    LQIController yawLqi{};           //yaw的lqi
    LQIController aim_pitchLqi{};     //aimpitch的lqi
    LQIController folding_pitchLqi{}; //foldingpitch的lqi

    LADRCInstance                  yawLadrc{};           //yaw的ladrc
    LADRCInstance                  aim_pitchLadrc{};     //小pitch的ladrc
    [[maybe_unused]] LADRCInstance folding_pitchLadrc{}; //todo:暂缓
    gimbal::sysid::Harness         aimSysIdHarness{};
    bool                           aimSysIdActive{};
    bool                           aimSysIdUseLadrc{};
    float                          aimSysIdTargetDeg{};
    gimbal::yaw_sysid::Harness     yawSysIdHarness{};
    bool                           yawSysIdActive{};
    float                          yawSysIdTargetDeg{};
    // 视觉自瞄 0x10 跟踪运行状态与 100 Hz -> 1 kHz 插值器（可在 EmberProbe 在线开关 visionAimEnabled）。
    volatile bool                        visionAimEnabled{kEnableVisionGimbalControl};
    bool                                 visionAimActiveYaw{};
    bool                                 visionAimActivePitch{};
    gimbal::sine::VisionTargetInterpolator yawVisionInterp{};
    uint32_t                             lastVisionYawSeq{};
    uint32_t                             lastVisionYawTick{};
    gimbal::sine::VisionTargetInterpolator pitchVisionInterp{};
    gimbal::VisionPitchHorizonEstimator  visionPitchHorizon{};
    uint32_t                             lastVisionPitchSeq{};
    uint32_t                             lastVisionPitchTick{};

    gimbal::sysid::Config ReadSysIdConfig()
    {
        const volatile auto& src = aimSysIdConfig;
        gimbal::sysid::Config dst{};
        dst.request_seq            = src.request_seq;
        dst.mode                   = src.mode;
        dst.use_ladrc              = src.use_ladrc;
        dst.apply_ladrc_config     = src.apply_ladrc_config;
        dst.omega_c_rad_s          = src.omega_c_rad_s;
        dst.omega_o_rad_s          = src.omega_o_rad_s;
        dst.b0                     = src.b0;
        dst.disturbance_limit      = src.disturbance_limit;
        dst.td_max_speed_dps       = src.td_max_speed_dps;
        dst.td_max_accel_dps2      = src.td_max_accel_dps2;
        dst.mit_kd                 = src.mit_kd;
        dst.gravity_horizontal_nm  = src.gravity_horizontal_nm;
        dst.gravity_level_deg      = src.gravity_level_deg;
        dst.gravity_sine_nm        = src.gravity_sine_nm;
        dst.max_travel_deg         = src.max_travel_deg;
        dst.max_speed_dps          = src.max_speed_dps;
        dst.exc_amplitude_nm       = src.exc_amplitude_nm;
        dst.exc_duration_ms        = src.exc_duration_ms;
        dst.exc_stab_kp            = src.exc_stab_kp;
        dst.exc_stab_kd            = src.exc_stab_kd;
        dst.step_deg               = src.step_deg;
        dst.step_hold_ms           = src.step_hold_ms;
        dst.multi_step_imu         = src.multi_step_imu;
        dst.sine_amp_deg           = src.sine_amp_deg;
        dst.sine_freq_hz           = src.sine_freq_hz;
        dst.sine_duration_ms       = src.sine_duration_ms;
        dst.sine_in_imu            = src.sine_in_imu;
        dst.sine_use_feedforward   = src.sine_use_feedforward;
        dst.sine_simulate_100hz    = src.sine_simulate_100hz;
        dst.sine_motor_per_imu     = src.sine_motor_per_imu;
        dst.sine_accel_scale       = src.sine_accel_scale;
        dst.sine_coulomb_nm        = src.sine_coulomb_nm;
        dst.sine_viscous_nm_per_dps = src.sine_viscous_nm_per_dps;
        return dst;
    }

    gimbal::yaw_sysid::Config ReadYawSysIdConfig()
    {
        const volatile auto& src = yawSysIdConfig;
        gimbal::yaw_sysid::Config dst{};
        dst.request_seq              = src.request_seq;
        dst.mode                     = src.mode;
        dst.use_ladrc                = src.use_ladrc;
        dst.apply_ladrc_config       = src.apply_ladrc_config;
        dst.omega_c_rad_s            = src.omega_c_rad_s;
        dst.omega_o_rad_s            = src.omega_o_rad_s;
        dst.b0                       = src.b0;
        dst.disturbance_limit        = src.disturbance_limit;
        dst.td_max_speed_dps         = src.td_max_speed_dps;
        dst.td_max_accel_dps2        = src.td_max_accel_dps2;
        dst.mit_kd                   = src.mit_kd;
        dst.max_travel_deg           = src.max_travel_deg;
        dst.max_speed_dps            = src.max_speed_dps;
        dst.exc_amplitude_nm         = src.exc_amplitude_nm;
        dst.exc_duration_ms          = src.exc_duration_ms;
        dst.exc_stab_kp              = src.exc_stab_kp;
        dst.exc_stab_kd              = src.exc_stab_kd;
        dst.step_deg                 = src.step_deg;
        dst.step_hold_ms             = src.step_hold_ms;
        dst.sine_amp_deg             = src.sine_amp_deg;
        dst.sine_freq_hz             = src.sine_freq_hz;
        dst.sine_duration_ms         = src.sine_duration_ms;
        dst.sine_use_feedforward     = src.sine_use_feedforward;
        dst.sine_simulate_100hz      = src.sine_simulate_100hz;
        dst.sine_inertia_nm_per_dps2 = src.sine_inertia_nm_per_dps2;
        dst.sine_viscous_nm_per_dps  = src.sine_viscous_nm_per_dps;
        dst.sine_coulomb_nm          = src.sine_coulomb_nm;
        dst.sine_accel_scale         = src.sine_accel_scale;
        return dst;
    }

    AxisFeedback              yawControlFeedback{};       //yaw的控制反馈
    AxisFeedback              aimControlFeedback{};       //aimpitch的控制反馈
    AxisFeedback              foldingControlFeedback{};   //foldingpitch的控制反馈
    float                     yawControlTargetSpeedDps{}; //位置模式下为摇杆给定的目标角度变化率，仅诊断。
    float                     aimControlTargetSpeedDps{};
    float                     foldingControlTargetSpeedDps{};
    serialTasks::AxisSnapshot yawControlSnapshot{};           //yaw控制快照
    serialTasks::AxisSnapshot aim_pitchControlSnapshot{};     //aimpitch控制快照
    serialTasks::AxisSnapshot folding_pitchControlSnapshot{}; //foldingpitch控制快照

    constexpr osThreadAttr_t taskAttrs = {
        .name       = "GimbalTask",
        .stack_size = 4096U,
        .priority   = osPriorityHigh,
    };

    /**
     * @brief 构造一个 DM 电机的纯转矩 MIT 初始化配置。
     * @param motor_type
     * @param master_id MIT 命令 ID，同时也用于核对反馈帧中的电机 ID。
     * @param feedback_id 电机反馈帧的 CAN ID。
     * @param reverse
     */
    MIT_Init_Config_s MakeMotorConfig(FDCAN_HandleTypeDef* can_handle, DMMotor_Type_e motor_type,
                                      uint32_t master_id, uint32_t feedback_id, bool reverse)
    {
        MIT_Init_Config_s config{};
        config.Motor_Type                      = motor_type;
        config.can_init_config.can_handle      = can_handle;
        config.can_init_config.master_id       = master_id;
        config.can_init_config.can_id          = feedback_id;
        config.can_init_config.use_fifo        = canConfig::fifo::CAN_RX_FIFO;
        config.protocol_limits                 = LimitsFor(motor_type);
        config.controller_param_init_config.Kp = 0.0F;
        config.controller_param_init_config.Kd = 0.0F;
        config.motor_reverse_flag              = reverse ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
        return config;
    }

    constexpr auto kRadToDeg = 57.29577951308232F;

    // MIT 量程跨界不是整圈，按驱动解包后的连续位置还原物理方向的单圈编码值。
    uint16_t PhysicalEncoderRaw(float totalPositionRad, bool reverse)
    {
        return MotorRawAngleFromRadians(reverse ? -totalPositionRad : totalPositionRad);
    }

    /** @brief 由原子复制的 DM 原始反馈转换为 LQI 使用的度、度/秒和 N·m。 */
    AxisFeedback MakeAxisFeedback(const DM_Motor_Measure_s& measure, int rx_init_flag, bool reverse)
    {
        AxisFeedback feedback;
        feedback.raw_angle         = PhysicalEncoderRaw(measure.total_position, reverse);
        feedback.total_angle_deg   = measure.total_position * kRadToDeg;
        feedback.speed_dps         = measure.velocity * kRadToDeg;
        feedback.torque_nm         = measure.torque;
        feedback.angle_epoch       = static_cast<uint32_t>(rx_init_flag);
        feedback.last_update_tick  = measure.last_update_tick;
        feedback.angle_initialized = rx_init_flag != 0;
        feedback.state             = measure.state;
        return feedback;
    }

    /** @brief 复制 DM 反馈，再转换为 LQI 使用的度、度/秒和 N·m。 */
    AxisFeedback FeedbackSnapshot(const DMMotorInstance& motor)
    {
        //关中断,保障操作原子性
        taskENTER_CRITICAL();
        const DM_Motor_Measure_s measure      = motor.measure;
        const int                rx_init_flag = motor.rx_init_flag;
        taskEXIT_CRITICAL();

        return MakeAxisFeedback(measure, rx_init_flag, motor.motor_reverse_flag == MOTOR_DIRECTION_REVERSE);
    }

    bool OutputRequested(const DMMotorInstance& motor)
    {
        return motor.stop_flag == MOTOR_ENABLE;
    }

    std::optional<uint32_t> lastYawEnableAttempt;

    void EnableAxis(DMMotorInstance* motor)
    {
        if (OutputRequested(*motor))
            return;
        if (motor == yawMotor)
        {
            const uint32_t now = osKernelGetTickCount();
            if (lastYawEnableAttempt && now - *lastYawEnableAttempt < kYawCanPeriodTicks)
                return;
            lastYawEnableAttempt = now;
        }
        DMMotorEnable(motor);
    }

    /** @brief 上电按各轴模式装载手填 K 或求解一次；非法配置时该轴保持禁用。 */
    void InitializeLqi(const char*              axis, const LQI_Model_s& model,
                       const LQI_Init_Config_s& source, LQIController&   controller,
                       GimbalLqiGainSource      gainSource)
    {
        controller.Disable();
        if (gainSource == GimbalLqiGainSource::Manual)
        {
            if (!controller.Configure(source))
            {
                LOGERROR("[gimbal] %s manual LQI K/limits invalid; axis disabled", axis);
                return;
            }
            LOGINFO("[gimbal] %s LQI ready, manual K", axis);
            return;
        }
        if (gainSource != GimbalLqiGainSource::BootSolve)
        {
            LOGERROR("[gimbal] %s LQI gain source invalid; axis disabled", axis);
            return;
        }
        //Region if BootSolve
        LQI_Solve_Result_s result{};
        const auto         status = LQI_Solve(model, source, result, kGimbalLqiSolverOptions);
        if (status != LQI_Solve_Status::Success)
        {
            LOGERROR("[gimbal] %s LQI solve failed: status=%u, iterations=%u; axis disabled",
                     axis, static_cast<unsigned>(status), static_cast<unsigned>(result.iterations));
            return;
        }
        auto config       = source;
        config.k_angle    = result.gain[0];
        config.k_speed    = result.gain[1];
        config.k_integral = result.gain[2];
        if (!controller.Configure(config))
        {
            LOGERROR("[gimbal] %s LQI limits/config invalid; axis disabled", axis);
            return;
        }
        LOGINFO("[gimbal] %s LQI ready, iterations=%u", axis, static_cast<unsigned>(result.iterations));
        //End
    }

    /** @brief 软件停止单轴并清位置目标和 LQI 历史；保留已求出的 K。 */
    void StopAxis(DMMotorInstance& motor, MotorAngleTarget& target, LQIController& lqi)
    {
        DMMotorStop(&motor);
        target.Reset();
        lqi.Reset();
    }

    /** @brief 遥控允许输出后先请求使能；收到新应答后才运行 Yaw 位置环。 */
    void UpdateYawPosition(bool outputAllowed, chassis::Mode mode, bool visionAimAllowed, float stick, float dtS)
    {
        yawStabilizing           = yawControlRequested = false;
        yawControlTargetSpeedDps = 0.0F;
        yawFollowOdometryEpoch   = 0U;

        if (yawMotor == nullptr)
            return;
        const bool homing          = foldAlignment.locked;
        const bool spinMode        = !homing && !kChassisWheelTestEnabled && mode == chassis::Mode::Spin;
        const bool gimbalFrameMode = !homing && !kChassisWheelTestEnabled && mode == chassis::Mode::GimbalFrame;
        const bool worldFrameMode  = !homing && !kChassisWheelTestEnabled && mode == chassis::Mode::WorldFrame;
        const bool compensateChassisYaw = spinMode || gimbalFrameMode;
        const uint32_t now              = osKernelGetTickCount();
        const uint32_t frequency        = osKernelGetTickFreq();
        imu::examen::EulerSample euler{};
        imu::examen::AngularRateSample angularRate{};
        const bool wantExamenAttitude = (kYawUseExamenDuringSpin && spinMode) ||
                                        (kYawUseExamenInGimbalFrame && (gimbalFrameMode || worldFrameMode));
        const bool attitudeAvailable  = wantExamenAttitude && imu::examen::LatestEuler(euler);
        const bool gyroAvailable      = attitudeAvailable && imu::examen::LatestAngularRate(angularRate) &&
                                        angleMath::Fresh(now, angularRate.tick, kYawAttitudeTimeoutMs, frequency);
        if (attitudeAvailable)
        {
            const float eulerRateDps            = kExamenYawToHeadingSign * euler.heading_rate_dps;
            const float resolvedRateDps         = yawRateResolver.Resolve(
                gyroAvailable, angularRate.tick, euler.roll_deg, euler.pitch_deg,
                angularRate.body_dps[1], angularRate.body_dps[2], eulerRateDps, kExamenYawToHeadingSign);
            yawControlAttitude                  = {};
            yawControlAttitude.roll_deg         = euler.roll_deg;
            yawControlAttitude.pitch_deg        = euler.pitch_deg;
            yawControlAttitude.yaw_deg          = kExamenYawToHeadingSign * euler.yaw_deg;
            yawControlAttitude.heading_deg      = kExamenYawToHeadingSign * euler.heading_deg;
            yawControlAttitude.heading_rate_dps = resolvedRateDps;
            yawControlAttitude.reference_epoch  = euler.reference_epoch;
            yawControlAttitude.tick             = euler.tick;
            yawControlAttitude.valid            = true;
            yawControlAttitude.heading_valid    = std::fabs(euler.pitch_deg) < 85.0F;
            yawControlAttitude.using_gyro_rate  = gyroAvailable && !yawRateResolver.GyroRejected();
        }
        else
        {
            yawControlAttitude = {};
        }
        const auto feedback         = FeedbackSnapshot(*yawMotor);
        yawControlFeedback          = feedback;
        const bool     encoderFresh = feedback.angle_initialized &&
                                      angleMath::Fresh(now, feedback.last_update_tick, kYawEncoderTimeoutMs,
                                                       frequency) &&
                                      std::isfinite(feedback.total_angle_deg) && std::isfinite(feedback.speed_dps);
        const bool attitudeFresh = attitudeAvailable && yawControlAttitude.heading_valid &&
                                    std::isfinite(yawControlAttitude.heading_deg) &&
                                    std::isfinite(yawControlAttitude.heading_rate_dps) &&
                                   angleMath::Fresh(now, yawControlAttitude.tick, kYawAttitudeTimeoutMs, frequency);
        const bool odometryReady = compensateChassisYaw && kYawAngleLimits.calibrated &&
                                    chassis::YawOdometryValid(yawOdometry) &&
                                    angleMath::Fresh(now, yawOdometryTick, chassis::kYawOdometryTimeoutMs, frequency);
        const auto source = gimbal::SelectYawFeedback(attitudeFresh, odometryReady);
        const bool useOdometry = source == gimbal::YawFeedbackSource::WheelOdometry;
        const bool useInertial = source == gimbal::YawFeedbackSource::Examen;
        const auto stop = [&]
        {
            yawPositionTarget.Reset();
            yawLqi.Reset();
            yawLadrc.Reset();
            yawSysIdActive = false;
            yawManualStickActive = false;
            visionAimActiveYaw = false;
            yawVisionInterp.Reset();
            lastVisionYawSeq = 0U;
            DMMotorSetMITDamping(yawMotor, 0.0F);
            DMMotorSetMITSpeed(yawMotor, 0.0F);
            if (OutputRequested(*yawMotor))
                DMMotorStop(yawMotor);
        };
        if (!outputAllowed)
        {
            yawFaultLatched = false;
            stop();
            return;
        }
        if (encoderFresh && feedback.state != DM_STATE_ENABLE && feedback.state != DM_STATE_DISABLE)
            yawFaultLatched = true;
        if (yawFaultLatched || !yawLqi.IsConfigured() || !std::isfinite(stick) ||
            !std::isfinite(dtS) || dtS <= 0.0F || dtS > kGimbalMaxDtS)
        {
            stop();
            return;
        }

        if (!OutputRequested(*yawMotor))
        {
            stop();
            DMMotorSetMITTorque(yawMotor, 0.0F);
            EnableAxis(yawMotor);
            return;
        }
        // 收到新的使能应答前保持零转矩，目标不在握手期间向前累积。
        if (yawMotor->enable_pending)
            return;
        if (!encoderFresh || feedback.state != DM_STATE_ENABLE)
        {
            yawFaultLatched = true;
            stop();
            return;
        }
        const auto yawSysIdCfg     = ReadYawSysIdConfig();
        const bool yawSysIdAllowed = !homing && outputAllowed && !yawFaultLatched && yawLqi.IsConfigured() &&
                                     OutputRequested(*yawMotor) && !yawMotor->enable_pending &&
                                     encoderFresh && feedback.state == DM_STATE_ENABLE &&
                                     std::fabs(feedback.total_angle_deg) < 1e6F;
        const auto yawSysIdRes = yawSysIdHarness.Step(
            yawSysIdCfg, yawSysIdAllowed, encoderFresh, stick,
            feedback.total_angle_deg, feedback.speed_dps, feedback.torque_nm,
            now, dtS, kGimbalTorqueLimitNm,
            yawLqi, yawLadrc, yawSysIdTrace, gimbal::yaw_sysid::kTraceCapacity);
        yawSysIdStatus = yawSysIdHarness.CurrentStatus();
        if (yawSysIdRes.just_finished)
        {
            yawPositionTarget.Reset();
            yawLqi.Reset();
            yawLadrc.Reset();
            DMMotorSetMITDamping(yawMotor, 0.0F);
            DMMotorSetMITSpeed(yawMotor, 0.0F);
        }
        if (yawSysIdRes.active)
        {
            yawSysIdActive           = true;
            yawManualStickActive     = false;
            yawSysIdTargetDeg        = yawSysIdRes.target_deg;
            yawControlTargetSpeedDps = yawSysIdRes.target_vel_dps;
            DMMotorSetMITDamping(yawMotor, yawSysIdRes.mit_kd);
            DMMotorSetMITSpeed(yawMotor, yawSysIdRes.target_vel_dps * angleMath::kDegToRad);
            DMMotorSetMITTorque(yawMotor, yawSysIdRes.torque_nm);
            yawControlRequested = true;
            return;
        }
        yawSysIdActive = false;
        const bool worldFeedback = useOdometry || useInertial;
        const float frameSign = worldFeedback ? kChassisGimbalFrameYawSign : 1.0F;
        const float motorToHeadingSign = kYawMotorToHeadingSign * frameSign;
        const float bodyRateDps = odometryReady ? static_cast<float>(yawOdometry.rate_ddps) / 10.0F : 0.0F;
        if (odometryReady)
        {
            const float bodyDeg = static_cast<float>(yawOdometry.heading_cdeg) / 100.0F;
            const float relativeDeg = YawRelativeHeadingFromEncoder(feedback.raw_angle) * frameSign +
                                      kChassisGimbalFrameOffsetDeg;
            yawWorldFeedback = gimbal::ComposeWorldYaw(bodyDeg, bodyRateDps, relativeDeg,
                                                       feedback.speed_dps * motorToHeadingSign);
        }
        const float angle = useOdometry ? yawWorldFeedback.heading_deg
                             : (useInertial ? yawControlAttitude.heading_deg
                                            : feedback.total_angle_deg * motorToHeadingSign);
        const float speed = useOdometry ? yawWorldFeedback.rate_dps
                             : (useInertial ? yawControlAttitude.heading_rate_dps
                                            : feedback.speed_dps * motorToHeadingSign);
        const uint32_t epoch = useInertial ? yawControlAttitude.reference_epoch : feedback.angle_epoch;
        const uint16_t odometryEpoch = useOdometry ? yawOdometry.epoch : 0U;
        if (yawFeedbackSource != source || yawReferenceEpoch != epoch || yawOdometryEpoch != odometryEpoch)
        {
            yawPositionTarget.Reset();
            yawManualStickActive = false;
            yawVisionInterp.Reset();
            lastVisionYawSeq = 0U;
        }
        if (!yawPositionTarget.Ready())
            yawLqi.Reset();
        yawReferenceEpoch = epoch;
        yawOdometryEpoch = odometryEpoch;
        yawFeedbackSource = source;
        const float headingStick = (worldFeedback ? CommandDeadband(stick) : stick) * kYawStickToHeadingSign * frameSign;
        const auto visionState = (visionAimAllowed && !homing && useInertial)
                                     ? vision::LatestAimState()
                                     : vision::AimState{};
        const bool useVisionYaw = visionState.track_active;
        visionAimActiveYaw = useVisionYaw;
        float visionYawAccelFfNm = 0.0F;
        bool targetValid = false;
        if (useVisionYaw)
        {
            yawManualStickActive = false;
            if (visionState.gimbal_seq != lastVisionYawSeq)
            {
                const float dtPktS = (lastVisionYawSeq != 0U && frequency > 0U)
                                         ? static_cast<float>(visionState.gimbal_tick - lastVisionYawTick) /
                                               static_cast<float>(frequency)
                                         : 0.01F;
                lastVisionYawSeq  = visionState.gimbal_seq;
                lastVisionYawTick = visionState.gimbal_tick;
                const float desiredWorldDeg =
                    angle + angleMath::Wrap180(kExamenYawToHeadingSign * visionState.yaw_deg - angle);
                const float desiredVelDps = std::clamp(kExamenYawToHeadingSign * visionState.yaw_speed_dps,
                                                       -kYawTargetRateDps, kYawTargetRateDps);
                yawVisionInterp.PushPacket(desiredWorldDeg, desiredVelDps, dtPktS, 0.005F, 6000.0F);
            }
            const auto traj = yawVisionInterp.Sample(dtS, false, 0.025F);
            targetValid = yawPositionTarget.TrackExternal(angle, traj.pos_deg, traj.vel_dps, epoch,
                                                          kYawTargetRateDps, kYawMaxTargetLeadDeg);
            visionYawAccelFfNm = std::clamp(kYawVisionAccelFeedforwardNmPerDps2 * traj.accel_dps2, -4.0F, 4.0F);
        }
        else
        {
            if (lastVisionYawSeq != 0U)
            {
                yawVisionInterp.Reset();
                lastVisionYawSeq = 0U;
            }
            const bool yawStickReleased = !homing && yawManualStickActive && headingStick == 0.0F;
            yawManualStickActive = !homing && headingStick != 0.0F;
            if (yawStickReleased &&
                yawPositionTarget.AnchorBrake(angle, speed, epoch, kYawBrakeAccelDps2, kYawMaxTargetLeadDeg))
            {
                yawLqi.Reset();
            }
            targetValid = homing
                ? yawPositionTarget.Home(
                      angle,
                      YawFoldHeadingErrorDeg(feedback.raw_angle, kChassisGimbalFrameOffsetDeg, kChassisGimbalFrameYawSign),
                      epoch, kYawTargetRateDps, kYawMaxTargetLeadDeg, dtS)
                : yawPositionTarget.Update(angle, epoch, headingStick, kYawTargetRateDps, kYawMaxTargetLeadDeg, dtS,
                                           kYawStickAccelDps2);
        }
        if (!targetValid)
        {
            stop();
            return;
        }

        yawControlTargetSpeedDps = yawPositionTarget.Rate();
        // 对地目标速度扣掉车体实测速度，得到电机相对车体的前馈速度。
        const float motorRateRefDps = std::clamp(yawControlTargetSpeedDps - bodyRateDps,
                                                 -kYawTargetRateDps, kYawTargetRateDps);

        // 对地速度阻尼 + 对地目标速度前馈合为 -k_speed_eff * (speed - yawControlTargetSpeedDps)，
        // 松杆时零虚假前馈，推杆超速时强力限速；相对电机转速仅保留微弱轴承粘性补偿。
        const float effectiveSpeedGain = useInertial ? kYawInertialSpeedGainNmPerDps : kYawLqiConfig.k_speed;
        const float extraInertialDampingNm = -(effectiveSpeedGain - kYawLqiConfig.k_speed) * speed;
        const float yawFeedforwardNm = extraInertialDampingNm +
                                       effectiveSpeedGain * yawControlTargetSpeedDps +
                                       kYawTargetSpeedFeedforwardNmPerDps * motorRateRefDps +
                                       visionYawAccelFfNm;
        const float headingTorque = yawLqi.Update(yawPositionTarget.Target(), angle, speed, dtS, yawFeedforwardNm);
        const float motorTorque = headingTorque * motorToHeadingSign;
        if (!kYawAngleLimits.AllowsSpeed(feedback.raw_angle,
                                         yawMotor->motor_reverse_flag == MOTOR_DIRECTION_REVERSE, motorTorque))
        {
            stop();
            return;
        }
        // 非小陀螺模式下启用 20 kHz 电机端阻尼：EXAMEN 惯性闭环用轻阻尼解耦底盘晃动，退化模式用强电机阻尼。
        const bool useYawMitDamping = !spinMode;
        const float yawMitKd = useInertial ? kYawInertialMitKd : kYawMitKd;
        DMMotorSetMITDamping(yawMotor, useYawMitDamping ? yawMitKd : 0.0F);
        DMMotorSetMITSpeed(yawMotor, useYawMitDamping
                                         ? motorRateRefDps * motorToHeadingSign * angleMath::kDegToRad
                                         : 0.0F);
        DMMotorSetMITTorque(yawMotor, motorTorque);
        if (odometryReady)
        {
            yawFollowTargetDeg = useInertial
                ? gimbal::ProjectOdometryFollowTargetDeg(yawWorldFeedback.heading_deg,
                                                         yawPositionTarget.Target(), angle)
                : angleMath::Wrap180(yawPositionTarget.Target());
            yawFollowOdometryEpoch = yawOdometry.epoch;
        }
        yawControlRequested = true;
        yawStabilizing = useInertial;
    }

    /**
    * @brief 更新单轴目标；急停、遥控失联或反馈超时后停止输出并清除目标。
    *  位置模式重新使能时先将目标同步到当前角度，避免重新追逐旧目标。
    * @param motor 电机实例
    * //todo read
    * @param target
    * @param lqi
    * @param outputAllowed
    * @param limits
    * @param stick
    * @param targetRateDps
    * @param dt_s
    * @param positionMode
    */
    void UpdateAxis(DMMotorInstance* motor, MotorAngleTarget&               target, LQIController& lqi,
                    bool             outputAllowed, const MotorAngleLimits& limits, float          stick,
                    float            targetRateDps, float                   dt_s, bool             positionMode = true,
                    float            pitchGravityNm = 0.0F,
                    std::optional<gimbal::MotorTargetBounds> targetBounds = std::nullopt,
                    bool             captureHold = false)
    {
        if (motor == nullptr)
            return;
        //保存当前电机反馈
        const AxisFeedback feedback = FeedbackSnapshot(*motor);
        if (motor == yawMotor)
        {
            yawControlFeedback       = feedback;
            yawControlTargetSpeedDps = 0.0F;
        }
        else if (motor == aimpitchMotor)
        {
            aimControlFeedback       = feedback;
            aimControlTargetSpeedDps = 0.0F;
        }
        else if (motor == foldingpitchMotor)
        {
            foldingControlFeedback       = feedback;
            foldingControlTargetSpeedDps = 0.0F;
        }

        const bool feedbackFresh = feedback.angle_initialized &&
                                   osKernelGetTickCount() - feedback.last_update_tick <=
                                   motor->feedback_timeout_ms;
        if (!outputAllowed || !lqi.IsConfigured())
        {
            StopAxis(*motor, target, lqi);
            return;
        }

        const uint32_t now = osKernelGetTickCount(); // 只读一次
        // 反馈不可信：撤转矩、保留目标与积分；长时间失联才重新锚定
        if (!feedbackFresh)
        {
            if (OutputRequested(*motor))
                DMMotorStop(motor);                    // 避免每 1ms 重复发零帧
            if (now - feedback.last_update_tick > 500) // 如 500ms
            {
                target.Reset();
                lqi.Reset();
            }
            return;
        }

        //防御代码
        if (!limits.continuous)
        {
            const bool reverse       = motor->motor_reverse_flag == MOTOR_DIRECTION_REVERSE;
            const bool allowPositive = limits.AllowsSpeed(feedback.raw_angle, reverse, 1.0F);
            const bool allowNegative = limits.AllowsSpeed(feedback.raw_angle, reverse, -1.0F);
            if (!allowPositive && !allowNegative)
            {
                StopAxis(*motor, target, lqi);
                return;
            }
            if (!allowPositive || !allowNegative)
            {
                const float recoverySpeed = stick * targetRateDps;
                if (!limits.AllowsSpeed(feedback.raw_angle, reverse, recoverySpeed))
                {
                    StopAxis(*motor, target, lqi);
                    return;
                }
                // 保护区撤销位置保持，仅用速度反馈增益执行手动向内退回。
                target.Reset();
                const float torqueNm = lqi.UpdateRecoverySpeed(recoverySpeed, feedback.speed_dps, dt_s);
                DMMotorSetMITTorque(motor, torqueNm);
                EnableAxis(motor);
                return;
            }
        }

        //防御代码
        if (!positionMode)
        {
            // 速度测试不累积角度目标；松杆后仅低增益速度制动，不保持位置。
            target.Reset();
            const float speedTarget = std::isfinite(stick)
                                          ? std::fmax(-1.0F, std::fmin(1.0F, stick)) * targetRateDps
                                          : 0.0F;
            if (motor == yawMotor)
                yawControlTargetSpeedDps = speedTarget;
            const float torqueNm = lqi.UpdateRecoverySpeed(speedTarget, feedback.speed_dps, dt_s);
            DMMotorSetMITTorque(motor, torqueNm);
            EnableAxis(motor);
            return;
        }

        //防御代码
        if (captureHold || !target.Ready() || target.Epoch() != feedback.angle_epoch)
        {
            const bool reverse = motor->motor_reverse_flag == MOTOR_DIRECTION_REVERSE;
            if (!target.Sync(limits, feedback.total_angle_deg, feedback.raw_angle,
                             feedback.angle_epoch, reverse))
            {
                StopAxis(*motor, target, lqi);
                return;
            }
            lqi.Reset();
            if (!captureHold && OutputRequested(*motor))
                DMMotorStop(motor);
        }

        //防御代码
        if (!target.Contains(limits, feedback.total_angle_deg))
        {
            StopAxis(*motor, target, lqi);
            return;
        }

        float targetAngleDeg = target.Step(limits, stick, targetRateDps, dt_s);
        bool targetClamped = false;
        if (targetBounds.has_value())
        {
            const float clampedTarget = std::clamp(targetAngleDeg, targetBounds->min_deg, targetBounds->max_deg);
            if (clampedTarget != targetAngleDeg)
            {
                (void)target.SetTarget(limits, clampedTarget);
                targetAngleDeg = target.Target();
                targetClamped = true;
            }
        }
        if (motor == aimpitchMotor)
            aimControlTargetSpeedDps = targetClamped ? 0.0F : stick * targetRateDps;
        if (motor == foldingpitchMotor)
            foldingControlTargetSpeedDps = stick * targetRateDps;
        if (motor == yawMotor && std::isfinite(stick) && std::isfinite(targetRateDps) &&
            targetRateDps >= 0.0F && std::isfinite(dt_s) && dt_s > 0.0F)
            yawControlTargetSpeedDps = std::fmax(-1.0F, std::fmin(1.0F, stick)) * targetRateDps;
        const float feedforwardNm = motor == yawMotor
                                        ? kYawTargetSpeedFeedforwardNmPerDps * yawControlTargetSpeedDps
                                        : (motor == aimpitchMotor ? pitchGravityNm : 0.0F);
        const bool useAimLadrc = motor == aimpitchMotor && aimSysIdUseLadrc && aim_pitchLadrc.IsConfigured();
        const float aimMitKd   = useAimLadrc ? std::fmax(0.0F, ReadSysIdConfig().mit_kd) : 0.0F;
        const float torqueNm   = useAimLadrc
                                     ? aim_pitchLadrc.Update(targetAngleDeg, feedback.total_angle_deg,
                                                             dt_s, 0.0F, pitchGravityNm,
                                                             aimMitKd * angleMath::kDegToRad, feedback.speed_dps)
                                     : lqi.Update(targetAngleDeg, feedback.total_angle_deg,
                                                  feedback.speed_dps, dt_s, feedforwardNm);
        if (motor == aimpitchMotor)
        {
            const float mitSpeedRadS = useAimLadrc
                                           ? aim_pitchLadrc.TrackingVelocity() * angleMath::kDegToRad
                                           : 0.0F;
            DMMotorSetMITDamping(motor, aimMitKd);
            DMMotorSetMITSpeed(motor, mitSpeedRadS);
        }
        else if (motor == foldingpitchMotor)
        {
            DMMotorSetMITDamping(motor, kFoldingPitchMitKd);
            DMMotorSetMITSpeed(motor, 0.0F);
        }
        DMMotorSetMITTorque(motor, torqueNm); //设置扭矩
        EnableAxis(motor);
    }

    /** @brief 每周期追踪当前选定的折叠轴编码器目标。 */
    bool UpdateFoldingPitchPreset(std::optional<uint16_t> rawTarget, bool outputAllowed, float dt_s)
    {
        if (foldingpitchMotor == nullptr)
            return false;

        auto& motor = *foldingpitchMotor;
        const AxisFeedback feedback = FeedbackSnapshot(motor);
        foldingControlFeedback = feedback;
        foldingControlTargetSpeedDps = 0.0F;

        const auto stop = [&motor]()
        {
            if (OutputRequested(motor))
                StopAxis(motor, folding_pitchTarget, folding_pitchLqi);
            else
            {
                folding_pitchTarget.Reset();
                folding_pitchLqi.Reset();
            }
        };

        const bool feedbackFresh = feedback.angle_initialized &&
                                   osKernelGetTickCount() - feedback.last_update_tick <= motor.feedback_timeout_ms;
        const bool motorHealthy = feedback.state == DM_STATE_DISABLE || feedback.state == DM_STATE_ENABLE;
        const bool reverse = motor.motor_reverse_flag == MOTOR_DIRECTION_REVERSE;
        const auto& limits = kFoldingPitchAngleLimits;
        if (!outputAllowed || !kEnableFoldingPitch || !kFoldingPitchPositionMode || !rawTarget ||
            !folding_pitchLqi.IsConfigured() || !feedbackFresh || !motorHealthy ||
            !std::isfinite(feedback.speed_dps) || !limits.calibrated)
        {
            stop();
            return false;
        }

        if (!folding_pitchTarget.Ready() || folding_pitchTarget.Epoch() != feedback.angle_epoch)
        {
            stop();
            if (!folding_pitchTarget.Sync(limits, feedback.total_angle_deg, feedback.raw_angle,
                                          feedback.angle_epoch, reverse))
                return false;
        }

        const float previousTarget = folding_pitchTarget.Target();
        const float relativeDeg = MotorEncoderDelta(limits.zero_raw, feedback.raw_angle) *
                                  kFoldingPitchCountToDeg * (reverse ? -1.0F : 1.0F);
        const float nominalLow  = reverse ? -std::max(kFoldingPitchFoldedDeg, kFoldingPitchUnfoldedDeg)
                                          : std::min(kFoldingPitchFoldedDeg, kFoldingPitchUnfoldedDeg);
        const float nominalHigh = reverse ? -std::min(kFoldingPitchFoldedDeg, kFoldingPitchUnfoldedDeg)
                                          : std::max(kFoldingPitchFoldedDeg, kFoldingPitchUnfoldedDeg);
        const bool recoveringFromSag = relativeDeg < nominalLow - 2.0F || relativeDeg > nominalHigh + 2.0F;
        const float stepRateDps = recoveringFromSag ? kFoldingPitchRecoveryRateDps : kFoldingPitchTargetRateDps;
        if (!folding_pitchTarget.Contains(limits, feedback.total_angle_deg) ||
            !folding_pitchTarget.StepToRaw(limits, *rawTarget, reverse, stepRateDps, dt_s))
        {
            stop();
            return false;
        }

        const float targetAngle = folding_pitchTarget.Target();
        const float targetSpeedDps = (targetAngle - previousTarget) / dt_s;
        foldingControlTargetSpeedDps = targetSpeedDps;
        const float torqueNm = folding_pitchLqi.Update(targetAngle, feedback.total_angle_deg, feedback.speed_dps, dt_s);
        DMMotorSetMITDamping(&motor, kFoldingPitchMitKd);
        DMMotorSetMITSpeed(&motor, targetSpeedDps * angleMath::kDegToRad);
        DMMotorSetMITTorque(&motor, torqueNm);
        EnableAxis(&motor);
        return OutputRequested(motor) && !motor.enable_pending && feedback.state == DM_STATE_ENABLE &&
               std::abs(MotorEncoderDelta(*rawTarget, feedback.raw_angle)) <= kPitchUnfoldedToleranceCounts &&
               std::fabs(feedback.speed_dps) <= kPitchSettledSpeedDps;
    }

    bool FoldFoldingPitchMotor(bool outputAllowed, float dt_s)
    {
        return UpdateFoldingPitchPreset(kFoldingPitchFoldedRaw, outputAllowed, dt_s);
    }

    bool UnfoldFoldingPitchMotor(bool outputAllowed, float dt_s)
    {
        return UpdateFoldingPitchPreset(kFoldingPitchUnfoldedRaw, outputAllowed, dt_s);
    }

    enum class PlatformPitchStatus { Unavailable, Enabling, Tracking, Lagging, Limited, EncoderOnly, PresetSettled };

    PlatformPitchStatus UpdatePlatformPitch(bool outputAllowed, gimbal::FoldCommand command,
                                            bool unfoldedEndpointReady, bool resumeAimAfterUnfold,
                                            bool levelAtEndpoint, bool visionAimAllowed, float stick, float dt_s)
    {
        const gimbal::FoldCommand requestedCommand = command;
        if (resumeAimAfterUnfold)
            command = gimbal::FoldCommand::Neutral;

        static std::optional<bool> encoderFallbackActive;
        static std::optional<float> presetReferenceDeg;
        static uint32_t presetReferenceEpoch = 0U;
        static bool presetActive = false;
        static bool manualStickActive = false;
        if (aimpitchMotor == nullptr)
        {
            presetReferenceDeg.reset();
            presetReferenceEpoch = 0U;
            taskENTER_CRITICAL();
            aimUnfoldedReference.Reset();
            taskEXIT_CRITICAL();
            return PlatformPitchStatus::Unavailable;
        }

        auto& motor = *aimpitchMotor;
        const auto feedback = FeedbackSnapshot(motor);
        aimControlFeedback = feedback;
        aimControlTargetSpeedDps = 0.0F;
        const auto stop = [&motor, command](bool clearPresetReference)
        {
            visionAimActivePitch = false;
            if (clearPresetReference)
            {
                presetReferenceDeg.reset();
                presetReferenceEpoch = 0U;
                visionPitchHorizon.Reset();
            }
            presetActive = false;
            manualStickActive = false;
            pitchVisionInterp.Reset();
            lastVisionPitchSeq = 0U;
            if (OutputRequested(motor))
                StopAxis(motor, aim_pitchTarget, aim_pitchLqi);
            else
            {
                aim_pitchTarget.Reset();
                aim_pitchLqi.Reset();
            }
            platformPitchTarget.Invalidate(command);
        };

        imu::examen::PitchSample sample{};
        const bool reverse = motor.motor_reverse_flag == MOTOR_DIRECTION_REVERSE;
        const bool feedbackFresh = feedback.angle_initialized &&
                                   osKernelGetTickCount() - feedback.last_update_tick <= motor.feedback_timeout_ms;
        const bool motorHealthy = feedback.state == DM_STATE_DISABLE || feedback.state == DM_STATE_ENABLE;
        taskENTER_CRITICAL();
        aimUnfoldedReference.Update(requestedCommand == gimbal::FoldCommand::Unfold, unfoldedEndpointReady,
                                    resumeAimAfterUnfold, feedbackFresh && motorHealthy,
                                    feedback.raw_angle, feedback.angle_epoch, feedback.total_angle_deg);
        taskEXIT_CRITICAL();
        const auto& limits = kAimPitchAngleLimits;
        const bool levelRequested = kAimPitchLevelWithExamen && levelAtEndpoint;
        const bool unfoldedImuLimitActive = resumeAimAfterUnfold && aimUnfoldedReference.Active() &&
                                            kAimPitchUnfoldedLimitsEnabled && InfantryInitialization::ENABLE_EXAMEN_IMU;
        const auto sysIdCfg = ReadSysIdConfig();
        aimSysIdUseLadrc = sysIdCfg.use_ladrc != 0U;
        const float horizGravityNm = aimSysIdUseLadrc ? sysIdCfg.gravity_horizontal_nm : kAimPitchHorizontalTorqueNm;
        const float levelGravityDeg = aimSysIdUseLadrc ? sysIdCfg.gravity_level_deg : kAimPitchLevelImuDeg;
        const float sineGravityNm = aimSysIdUseLadrc ? sysIdCfg.gravity_sine_nm : kAimPitchGravitySineTorqueNm;

        // 编码器手动模式也可读取姿态做负载补偿与展开态 ±30° 俯仰限位，不改变位置反馈源。
        const bool gravityEnabled = InfantryInitialization::ENABLE_EXAMEN_IMU &&
                                    (horizGravityNm != 0.0F || sineGravityNm != 0.0F);
        const bool havePitchSample = (kGimbalUseExamenFeedback || levelRequested || gravityEnabled ||
                                      unfoldedImuLimitActive || sysIdCfg.mode != 0U ||
                                      (InfantryInitialization::ENABLE_EXAMEN_IMU &&
                                       (visionAimAllowed ||
                                        command == gimbal::FoldCommand::Fold ||
                                        command == gimbal::FoldCommand::Unfold))) &&
                                     imu::examen::LatestPitch(sample) && std::fabs(sample.pitch_deg) < 85.0F;
        const float gravityNm = gimbal::PitchGravityNm(horizGravityNm, levelGravityDeg,
                                                       gravityEnabled && havePitchSample, sample.pitch_deg,
                                                       sineGravityNm);
        const bool pitchOuterValid = kGimbalUseExamenFeedback && havePitchSample;
        const bool sysIdAllowed = outputAllowed && aim_pitchLqi.IsConfigured() && feedbackFresh && motorHealthy &&
                                  OutputRequested(motor) && !motor.enable_pending && feedback.state == DM_STATE_ENABLE &&
                                  std::isfinite(feedback.total_angle_deg) && std::fabs(feedback.total_angle_deg) < 1e6F;
        const auto sysIdRes = aimSysIdHarness.Step(
            sysIdCfg, sysIdAllowed, feedbackFresh && motorHealthy, stick,
            feedback.total_angle_deg, feedback.speed_dps, feedback.torque_nm,
            havePitchSample, sample.pitch_deg, osKernelGetTickCount(), dt_s, kAimPitchTorqueLimitNm,
            aim_pitchLqi, aim_pitchLadrc, aimSysIdTrace, gimbal::sysid::kTraceCapacity);
        aimSysIdStatus = aimSysIdHarness.CurrentStatus();
        if (sysIdRes.just_finished && feedbackFresh && motorHealthy)
        {
            (void)aim_pitchTarget.Sync(limits, feedback.total_angle_deg, feedback.raw_angle,
                                       feedback.angle_epoch, reverse);
            aim_pitchLqi.Reset();
            aim_pitchLadrc.Reset();
        }
        if (sysIdRes.active)
        {
            visionAimActivePitch = false;
            aimSysIdActive = true;
            aimSysIdTargetDeg = sysIdRes.target_deg;
            const bool useLadrcDamping = sysIdCfg.use_ladrc != 0U &&
                                         (sysIdCfg.mode == static_cast<uint32_t>(gimbal::sysid::Mode::StepTest) ||
                                          sysIdCfg.mode == static_cast<uint32_t>(gimbal::sysid::Mode::MultiStep) ||
                                          sysIdCfg.mode == static_cast<uint32_t>(gimbal::sysid::Mode::SineTrack));
            DMMotorSetMITDamping(&motor, useLadrcDamping ? std::fmax(0.0F, sysIdCfg.mit_kd) : 0.0F);
            DMMotorSetMITSpeed(&motor, useLadrcDamping
                                           ? sysIdRes.target_vel_dps * angleMath::kDegToRad
                                           : 0.0F);
            DMMotorSetMITTorque(&motor, sysIdRes.torque_nm);
            EnableAxis(&motor);
            return PlatformPitchStatus::EncoderOnly;
        }
        aimSysIdActive = false;

        if (!outputAllowed || !aim_pitchLqi.IsConfigured() || !feedbackFresh || !motorHealthy ||
            !std::isfinite(feedback.total_angle_deg) || !std::isfinite(feedback.speed_dps) ||
            (!pitchOuterValid && kRequireExamenAttitude))
        {
            // 仅在反馈丢失或电机故障时清空预设圈数基准，普通失能/SWB 过中位不丢基准。
            stop(!feedbackFresh || !motorHealthy);
            return PlatformPitchStatus::Unavailable;
        }

        if (command == gimbal::FoldCommand::Fold || command == gimbal::FoldCommand::Unfold)
        {
            visionAimActivePitch = false;
            visionPitchHorizon.Reset();
            manualStickActive = false;
            constexpr uint16_t arcMidpoint = gimbal::DecreasingPitchArcMidpoint(kAimPitchFoldedRaw,
                                                                               kAimPitchUnfoldedRaw);
            const float countToDeg = reverse ? -gimbal::kPitchCountToDeg : gimbal::kPitchCountToDeg;
            const bool needReference = !presetReferenceDeg || presetReferenceEpoch != feedback.angle_epoch;
            if (!presetActive || !aim_pitchTarget.Ready() || aim_pitchTarget.Epoch() != feedback.angle_epoch ||
                needReference)
            {
                if (!aim_pitchTarget.Sync(limits, feedback.total_angle_deg, feedback.raw_angle,
                                          feedback.angle_epoch, reverse))
                {
                    stop(false);
                    return PlatformPitchStatus::Limited;
                }
                aim_pitchLqi.Reset();
                platformPitchTarget.Invalidate(gimbal::FoldCommand::Neutral);
                if (needReference)
                {
                    bool nearFoldedEndpoint   = false;
                    bool nearUnfoldedEndpoint = false;
                    if (foldingpitchMotor != nullptr && kFoldingPitchFoldedRaw && kFoldingPitchUnfoldedRaw)
                    {
                        const auto foldFb = FeedbackSnapshot(*foldingpitchMotor);
                        const bool foldFresh = foldFb.angle_initialized &&
                                               osKernelGetTickCount() - foldFb.last_update_tick <=
                                                   foldingpitchMotor->feedback_timeout_ms;
                        if (foldFresh)
                        {
                            const int distFolded = std::abs(MotorEncoderDelta(*kFoldingPitchFoldedRaw, foldFb.raw_angle));
                            const int distUnfolded = std::abs(MotorEncoderDelta(*kFoldingPitchUnfoldedRaw, foldFb.raw_angle));
                            nearFoldedEndpoint   = distFolded < distUnfolded;
                            nearUnfoldedEndpoint = distUnfolded <= distFolded;
                        }
                    }
                    presetReferenceDeg = gimbal::ResolvePitchArcReferenceDeg(
                        kAimPitchFoldedRaw, kAimPitchUnfoldedRaw,
                        feedback.raw_angle, feedback.total_angle_deg, countToDeg,
                        nearFoldedEndpoint, nearUnfoldedEndpoint,
                        havePitchSample, sample.pitch_deg, levelGravityDeg,
                        kPlatformMotorToPitchSign, kAimPitchMotorDegPerImuDeg);
                    presetReferenceEpoch = feedback.angle_epoch;
                }
                presetActive = true;
            }

            const uint16_t rawTarget = command == gimbal::FoldCommand::Fold ? kAimPitchFoldedRaw : kAimPitchUnfoldedRaw;

            //预设编码器位置
            const float preset = gimbal::PitchArcTargetDeg(arcMidpoint, rawTarget, *presetReferenceDeg, countToDeg);
            const float previousTarget = aim_pitchTarget.Target();
            float destination = preset;
            bool levelSettled = true;
            if (levelRequested)
            {
                const float lower = preset - kAimPitchLevelTrimDeg;
                const float upper = preset + kAimPitchLevelTrimDeg;
                const float pitchError = kAimPitchLevelImuDeg - sample.pitch_deg;
                if (havePitchSample && std::fabs(pitchError) > kPlatformPitchToleranceDeg)
                {
                    const float desired = feedback.total_angle_deg +
                                          kPlatformPitchKp * pitchError * kPlatformMotorToPitchSign;
                    destination = std::clamp(desired, lower, upper);
                    // 微调量用尽时，仍允许用户在展开后手动接管。
                    levelSettled = desired <= lower || desired >= upper;
                }
                else
                    destination = std::clamp(previousTarget, lower, upper);
            }
            if (!aim_pitchTarget.Contains(limits, feedback.total_angle_deg) ||
                !aim_pitchTarget.Contains(limits, destination))
            {
                stop(false);
                return PlatformPitchStatus::Limited;
            }

            EnableAxis(&motor);
            if (!OutputRequested(motor) || motor.enable_pending || feedback.state != DM_STATE_ENABLE)
                return PlatformPitchStatus::Enabling;

            const float rateDps = levelRequested ? kAimPitchLevelRateDps : kAimPitchPresetRateDps;
            const float maxStep = rateDps * dt_s;
            const float step = std::clamp(destination - previousTarget, -maxStep, maxStep);
            const float target = aim_pitchTarget.Step(limits, step / maxStep, rateDps, dt_s);
            aimControlTargetSpeedDps = (target - previousTarget) / dt_s;
            DMMotorSetMITDamping(&motor, kAimPitchPresetMitKd);
            DMMotorSetMITSpeed(&motor, levelRequested ? 0.0F : aimControlTargetSpeedDps * angleMath::kDegToRad);
            const float presetTorqueNm = std::clamp(
                aim_pitchLqi.Update(target, feedback.total_angle_deg, feedback.speed_dps, dt_s, gravityNm),
                -kAimPitchPresetTorqueLimitNm, kAimPitchPresetTorqueLimitNm);
            DMMotorSetMITTorque(&motor, presetTorqueNm);
            const float toleranceDeg = kPitchUnfoldedToleranceCounts * gimbal::kPitchCountToDeg;
            if (levelSettled && std::fabs(feedback.total_angle_deg - destination) <= toleranceDeg &&
                std::fabs(feedback.speed_dps) <= kPitchSettledSpeedDps)
                return PlatformPitchStatus::PresetSettled;
            return PlatformPitchStatus::EncoderOnly;
        }

        // SWB 切档经过中位 Neutral 时保留连续角基准，避免跨 raw=2627 跳变点重算错一整圈 (±360°)。
        if (presetActive)
        {
            presetActive = false;
            visionPitchHorizon.Reset();
            if (resumeAimAfterUnfold)
            {
                encoderFallbackActive = !pitchOuterValid;
                aim_pitchTarget.Reset();
                aim_pitchLqi.Reset();
                aim_pitchLadrc.Reset();
            }
            else
            {
                aim_pitchTarget.Reset();
                aim_pitchLqi.Reset();
            }
            platformPitchTarget.Invalidate(command);
        }

        const float limitedStick = gimbal::ClampStickForImuPitchLimit(
            unfoldedImuLimitActive, havePitchSample, sample.pitch_deg, levelGravityDeg,
            kAimPitchUnfoldedLimitCfg, kPlatformMotorToPitchSign, stick, kAimPitchTargetRateDps);

        const bool stickReleased = manualStickActive && limitedStick == 0.0F;
        manualStickActive = limitedStick != 0.0F;
        if constexpr (!kRequireExamenAttitude)
        {
            const bool encoderFallback = !pitchOuterValid;
            if (!encoderFallbackActive.has_value() || encoderFallback != *encoderFallbackActive)
            {
                aim_pitchTarget.Reset();
                aim_pitchLqi.Reset();
                platformPitchTarget.Invalidate(encoderFallbackActive.has_value()
                                                   ? command : gimbal::FoldCommand::Disabled);
                encoderFallbackActive = encoderFallback;
            }
            if (encoderFallback)
            {
                const auto imuMotorTargetBounds = gimbal::ComputeMotorTargetBoundsForImuPitchLimit(
                    unfoldedImuLimitActive, havePitchSample, feedback.total_angle_deg,
                    sample.pitch_deg, levelGravityDeg, kAimPitchUnfoldedLimitCfg,
                    kPlatformMotorToPitchSign, kAimPitchMotorDegPerImuDeg);
                const bool usingAimLadrc = aimSysIdUseLadrc && aim_pitchLadrc.IsConfigured();
                const float horizonMotorDeg = visionPitchHorizon.Update(
                    havePitchSample, feedback.angle_epoch, feedback.total_angle_deg, feedback.speed_dps,
                    sample.pitch_deg, levelGravityDeg, kPlatformMotorToPitchSign, kAimPitchMotorDegPerImuDeg, dt_s);
                const auto visionState = (visionAimAllowed && havePitchSample && usingAimLadrc &&
                                          visionPitchHorizon.Ready())
                                             ? vision::LatestAimState()
                                             : vision::AimState{};
                const bool useVisionPitch = visionState.track_active;
                visionAimActivePitch = useVisionPitch;
                if (useVisionPitch)
                {
                    manualStickActive = false;
                    if (!aim_pitchTarget.Ready() || aim_pitchTarget.Epoch() != feedback.angle_epoch)
                    {
                        if (!aim_pitchTarget.Sync(limits, feedback.total_angle_deg, feedback.raw_angle,
                                                  feedback.angle_epoch, reverse))
                        {
                            stop(false);
                            return PlatformPitchStatus::Limited;
                        }
                        aim_pitchLqi.Reset();
                    }
                    if (!aim_pitchTarget.Contains(limits, feedback.total_angle_deg))
                    {
                        stop(false);
                        return PlatformPitchStatus::Limited;
                    }
                    const uint32_t tickFreq = osKernelGetTickFreq();
                    if (visionState.gimbal_seq != lastVisionPitchSeq)
                    {
                        const float dtPktS = (lastVisionPitchSeq != 0U && tickFreq > 0U)
                                                 ? static_cast<float>(visionState.gimbal_tick - lastVisionPitchTick) /
                                                       static_cast<float>(tickFreq)
                                                 : 0.01F;
                        lastVisionPitchSeq  = visionState.gimbal_seq;
                        lastVisionPitchTick = visionState.gimbal_tick;
                        const float minImu = unfoldedImuLimitActive
                                                 ? (levelGravityDeg + kAimPitchUnfoldedMinDeg)
                                                 : -30.0F;
                        const float maxImu = unfoldedImuLimitActive
                                                 ? (levelGravityDeg + kAimPitchUnfoldedMaxDeg)
                                                 : 30.0F;
                        const float clampedImuDeg = std::clamp(visionState.pitch_deg, minImu, maxImu);
                        // 使用自适应低通的对地水平电机角基准 horizonMotorDeg 映射绝对对地目标：
                        // 消除固定编码器零点误差与车体坡度静差，同时抑制快速机动时 200 Hz IMU 延迟引起的重影超调。
                        float desiredMotorDeg = horizonMotorDeg +
                                                (clampedImuDeg - levelGravityDeg) *
                                                    static_cast<float>(kPlatformMotorToPitchSign) *
                                                    kAimPitchMotorDegPerImuDeg;
                        if (imuMotorTargetBounds.has_value())
                            desiredMotorDeg = std::clamp(desiredMotorDeg, imuMotorTargetBounds->min_deg,
                                                         imuMotorTargetBounds->max_deg);
                        const float desiredMotorVelDps = std::clamp(
                            visionState.pitch_speed_dps * static_cast<float>(kPlatformMotorToPitchSign) *
                                kAimPitchMotorDegPerImuDeg,
                            -kAimPitchTargetRateDps, kAimPitchTargetRateDps);
                        pitchVisionInterp.PushPacket(desiredMotorDeg, desiredMotorVelDps, dtPktS, 0.005F, 6000.0F);
                    }
                    const auto traj = pitchVisionInterp.Sample(dt_s, false, 0.025F);
                    float targetMotorDeg = traj.pos_deg;
                    if (imuMotorTargetBounds.has_value())
                        targetMotorDeg = std::clamp(targetMotorDeg, imuMotorTargetBounds->min_deg,
                                                    imuMotorTargetBounds->max_deg);
                    if (!aim_pitchTarget.SetTarget(limits, targetMotorDeg))
                    {
                        stop(false);
                        return PlatformPitchStatus::Limited;
                    }
                    aimControlTargetSpeedDps = traj.vel_dps;
                    const float mitKd = std::fmax(0.0F, ReadSysIdConfig().mit_kd);
                    const float frictionFfNm = gimbal::sine::FrictionFeedforwardNm(
                        traj.vel_dps, kAimPitchVisionCoulombNm, kAimPitchVisionViscousNmPerDps);
                    const float torqueNm = aim_pitchLadrc.UpdateTrajectory(
                        aim_pitchTarget.Target(), traj.vel_dps, traj.accel_dps2 * kAimPitchVisionAccelScale,
                        feedback.total_angle_deg, dt_s, frictionFfNm, gravityNm,
                        mitKd * angleMath::kDegToRad, feedback.speed_dps);
                    DMMotorSetMITDamping(&motor, mitKd);
                    DMMotorSetMITSpeed(&motor, traj.vel_dps * angleMath::kDegToRad);
                    DMMotorSetMITTorque(&motor, torqueNm);
                    EnableAxis(&motor);
                    if (!OutputRequested(motor) || motor.enable_pending || aimControlFeedback.state != DM_STATE_ENABLE)
                        return PlatformPitchStatus::Enabling;
                    return PlatformPitchStatus::EncoderOnly;
                }
                if (lastVisionPitchSeq != 0U)
                {
                    pitchVisionInterp.Reset();
                    lastVisionPitchSeq = 0U;
                }
                if (stickReleased && aim_pitchTarget.Ready() &&
                    aim_pitchTarget.Epoch() == feedback.angle_epoch)
                {
                    if (usingAimLadrc)
                    {
                        // LADRC 带二阶 TD 时，松杆将目标落至当前平滑刹车终点（并受展开态 IMU 限位约束），
                        // 避免反向阶跃触发回拉与振铃；若因触及展开态 IMU 软限位归零，则停在当前目标不继续向外推进。
                        const bool clampedByImuLimit = unfoldedImuLimitActive && stick != 0.0F;
                        if (!clampedByImuLimit && aim_pitchLadrc.HasEstimate())
                        {
                            float stopTarget = aim_pitchLadrc.BrakingStopTarget();
                            if (imuMotorTargetBounds.has_value())
                                stopTarget = std::clamp(stopTarget, imuMotorTargetBounds->min_deg,
                                                        imuMotorTargetBounds->max_deg);
                            (void)aim_pitchTarget.SetTarget(limits, stopTarget);
                        }
                    }
                    else
                    {
                        // 松杆时只锁存一次实测位置，清除上一段运动的积分。
                        (void)aim_pitchTarget.Sync(limits, feedback.total_angle_deg, feedback.raw_angle,
                                                   feedback.angle_epoch, reverse);
                        aim_pitchLqi.Reset();
                    }
                }
                // 回中可以解除中断运动后的锁定，无姿态时只闭环电机相对角度。
                if (command == gimbal::FoldCommand::Neutral)
                    platformPitchTarget.Invalidate(command);
                UpdateAxis(aimpitchMotor, aim_pitchTarget, aim_pitchLqi, outputAllowed, limits,
                           limitedStick, kAimPitchTargetRateDps, dt_s, kAimPitchPositionMode, gravityNm,
                           imuMotorTargetBounds);
                if (!aim_pitchTarget.Ready())
                    return PlatformPitchStatus::Limited;
                if (!OutputRequested(motor) || motor.enable_pending || aimControlFeedback.state != DM_STATE_ENABLE)
                    return PlatformPitchStatus::Enabling;
                return PlatformPitchStatus::EncoderOnly;
            }
        }

        if (!limits.AllowsSpeed(feedback.raw_angle, reverse, 0.0F))
        {
            // SWB 回中后保留原有的手动向内退回操作。
            platformPitchTarget.Invalidate(command);
            if (command == gimbal::FoldCommand::Neutral)
                UpdateAxis(aimpitchMotor, aim_pitchTarget, aim_pitchLqi, outputAllowed, limits,
                           limitedStick, kAimPitchTargetRateDps, dt_s, true, gravityNm);
            else if (OutputRequested(motor) || aim_pitchTarget.Ready())
                stop(false);
            return PlatformPitchStatus::Limited;
        }

        if (!aim_pitchTarget.Ready() || aim_pitchTarget.Epoch() != feedback.angle_epoch)
        {
            if (aim_pitchTarget.Ready())
                stop(false);
            if (!aim_pitchTarget.Sync(limits, feedback.total_angle_deg, feedback.raw_angle,
                                      feedback.angle_epoch, reverse))
            {
                stop(false);
                return PlatformPitchStatus::Unavailable;
            }
            aim_pitchLqi.Reset();
        }

        if (!aim_pitchTarget.Contains(limits, feedback.total_angle_deg))
        {
            stop(false);
            return PlatformPitchStatus::Limited;
        }

        const float minImuTarget = unfoldedImuLimitActive ? levelGravityDeg + kAimPitchUnfoldedMinDeg : -85.0F;
        const float maxImuTarget = unfoldedImuLimitActive ? levelGravityDeg + kAimPitchUnfoldedMaxDeg : 85.0F;
        platformPitchTarget.Update(command, sample.pitch_deg, stick, kAimPitchTargetRateDps, dt_s,
                                   minImuTarget, maxImuTarget);
        EnableAxis(&motor);
        if (!OutputRequested(motor) || motor.enable_pending || feedback.state != DM_STATE_ENABLE)
            return PlatformPitchStatus::Enabling;

        const float pitchError = platformPitchTarget.Error(sample.pitch_deg);
        const float motorCorrection = std::clamp(kPlatformPitchKp * pitchError * kPlatformMotorToPitchSign,
                                                 -kPlatformMaxCorrectionDeg, kPlatformMaxCorrectionDeg);
        const float desiredAngle = feedback.total_angle_deg + motorCorrection;
        const float previousTarget = aim_pitchTarget.Target();
        const float step = std::clamp(desiredAngle - previousTarget,
                                      -kAimPitchTargetRateDps * dt_s, kAimPitchTargetRateDps * dt_s);
        const float targetAngle = aim_pitchTarget.Step(limits, step / (kAimPitchTargetRateDps * dt_s),
                                                       kAimPitchTargetRateDps, dt_s);
        aimControlTargetSpeedDps = (targetAngle - previousTarget) / dt_s;
        const float torque = aim_pitchLqi.Update(targetAngle, feedback.total_angle_deg, feedback.speed_dps,
                                                dt_s, gravityNm);
        DMMotorSetMITDamping(&motor, 0.0F);
        DMMotorSetMITSpeed(&motor, 0.0F);
        DMMotorSetMITTorque(&motor, torque);

        if (std::fabs(pitchError) > kPlatformPitchToleranceDeg && !aim_pitchTarget.Contains(limits, desiredAngle))
            return PlatformPitchStatus::Limited;
        return std::fabs(pitchError) <= kPlatformMaxFoldingPitchErrorDeg
                   ? PlatformPitchStatus::Tracking : PlatformPitchStatus::Lagging;
    }

    gimbal::FoldCommand FoldSelection(const rc::RC_Data_s& remote)
    {
        switch (remote.CH8_SWB_e)
        {
            case rc::CH_SW_Status_c::UP: return gimbal::FoldCommand::Fold;
            case rc::CH_SW_Status_c::DOWN: return gimbal::FoldCommand::Unfold;
            case rc::CH_SW_Status_c::MIDDLE: return gimbal::FoldCommand::Neutral;
            default: return gimbal::FoldCommand::Disabled;
        }
    }

    void UpdatePitchAxes(gimbal::FoldCommand command, bool outputAllowed, bool visionAimAllowed,
                         float stick, float dt_s)
    {
        static gimbal::PitchPresetHandoff presetHandoff;
        static bool holdingForYaw = false;
        if constexpr (kPlatformMotorToPitchSign == 0)
        {
            // 保留手动控制以便标定方向。标定完成前禁止折叠电机推进。
            UpdateAxis(aimpitchMotor, aim_pitchTarget, aim_pitchLqi, outputAllowed && kEnableAimPitch,
                       kAimPitchAngleLimits, stick, kAimPitchTargetRateDps, dt_s);
            UpdateFoldingPitchPreset(std::nullopt, outputAllowed, dt_s);
            return;
        }

        // 等待 Yaw 回正或折叠态中位保持时，仅在进入瞬间锁存当前双 Pitch 角度，避免重力下垂与误折。
        const bool hold = outputAllowed && foldAlignment.locked &&
                          (command == gimbal::FoldCommand::Neutral ||
                           (command == gimbal::FoldCommand::Fold && !foldAlignment.aligned));
        if (hold)
        {
            const bool capture = !holdingForYaw;
            if (capture)
            {
                aim_pitchTarget.Reset();
                folding_pitchTarget.Reset();
                presetHandoff = {};
            }
            holdingForYaw = true;
            const auto sysIdCfg = ReadSysIdConfig();
            aimSysIdUseLadrc    = sysIdCfg.use_ladrc != 0U;
            const float horizGravityNm = aimSysIdUseLadrc ? sysIdCfg.gravity_horizontal_nm : kAimPitchHorizontalTorqueNm;
            const float levelGravityDeg = aimSysIdUseLadrc ? sysIdCfg.gravity_level_deg : kAimPitchLevelImuDeg;
            const float sineGravityNm = aimSysIdUseLadrc ? sysIdCfg.gravity_sine_nm : kAimPitchGravitySineTorqueNm;
            imu::examen::PitchSample sample{};
            const bool fresh = InfantryInitialization::ENABLE_EXAMEN_IMU &&
                               imu::examen::LatestPitch(sample) && std::fabs(sample.pitch_deg) < 85.0F;
            const float gravity = gimbal::PitchGravityNm(horizGravityNm, levelGravityDeg, fresh,
                                                         sample.pitch_deg, sineGravityNm);
            UpdateAxis(aimpitchMotor, aim_pitchTarget, aim_pitchLqi, kEnableAimPitch, kAimPitchAngleLimits,
                       0.0F, kAimPitchTargetRateDps, dt_s, true, gravity, std::nullopt, capture);
            UpdateAxis(foldingpitchMotor, folding_pitchTarget, folding_pitchLqi, kEnableFoldingPitch,
                       kFoldingPitchAngleLimits, 0.0F, kFoldingPitchTargetRateDps, dt_s, true, 0.0F,
                       std::nullopt, capture);
            return;
        }
        holdingForYaw = false;

        const bool visionDemand = visionAimAllowed && vision::LatestAimState().track_active;
        presetHandoff.Select(command, outputAllowed && (stick != 0.0F || visionDemand));
        const bool manualAim = presetHandoff.ManualAim();
        const auto status = UpdatePlatformPitch(outputAllowed && kEnableAimPitch, command, presetHandoff.Ready(),
                                                manualAim, presetHandoff.LevelAtEndpoint(), visionAimAllowed, stick,
                                                dt_s);
        const bool foldRequested = command == gimbal::FoldCommand::Fold || command == gimbal::FoldCommand::Unfold;
        const bool aimBlocked = status == PlatformPitchStatus::Unavailable || status == PlatformPitchStatus::Limited;
        if (foldRequested && !manualAim && aimBlocked)
            platformPitchTarget.BlockFolding();

        const bool aimSettled = status == PlatformPitchStatus::PresetSettled;
        const bool pitchReady = manualAim ? !aimBlocked :
            aimSettled || status == PlatformPitchStatus::EncoderOnly ||
            (status == PlatformPitchStatus::Tracking && platformPitchTarget.FoldingAllowed());
        bool foldingSettled = false;
        if (!outputAllowed || !pitchReady)
            UpdateFoldingPitchPreset(std::nullopt, outputAllowed, dt_s);//TODO：这里的分支和后面的冗余了
        else if (command == gimbal::FoldCommand::Fold)
            foldingSettled = FoldFoldingPitchMotor(outputAllowed, dt_s);
        else if (command == gimbal::FoldCommand::Unfold)
            foldingSettled = UnfoldFoldingPitchMotor(outputAllowed, dt_s);
        else
            UpdateFoldingPitchPreset(std::nullopt, outputAllowed, dt_s);

        presetHandoff.Update(aimSettled, foldingSettled);
    }

    /** @brief 使用本次计算反馈发布诊断；禁止在此重新读取最新电机反馈。 */
    void PublishYawControlSnapshot()
    {
        if (yawMotor == nullptr)
            return;
        serialTasks::AxisSnapshot snapshot{};
        snapshot.encoder = {
            .raw              = yawControlFeedback.raw_angle,
            .seen             = yawControlFeedback.angle_initialized,
            .last_update_tick = yawControlFeedback.last_update_tick
        };
        const bool outputRequested = OutputRequested(*yawMotor) && !yawMotor->enable_pending;
        snapshot.position_actual_deg = yawControlFeedback.total_angle_deg * kYawMotorToHeadingSign;
        snapshot.speed_actual_dps = yawControlFeedback.speed_dps * kYawMotorToHeadingSign;
        const bool usingOdometry = yawOdometryEpoch != 0U && yawPositionTarget.Ready();
        if (usingOdometry)
        {
            snapshot.position_actual_deg = yawWorldFeedback.heading_deg;
            snapshot.speed_actual_dps = yawWorldFeedback.rate_dps;
        }
        else if (yawStabilizing)
        {
            snapshot.position_actual_deg = yawControlAttitude.heading_deg;
            snapshot.speed_actual_dps = yawControlAttitude.heading_rate_dps;
        }
        snapshot.position_target_deg = snapshot.position_actual_deg;
        if constexpr (kYawPositionMode)
        {
            if (yawPositionTarget.Ready())
                snapshot.position_target_deg = yawPositionTarget.Target();
        }
        snapshot.speed_target_dps        = outputRequested ? yawControlTargetSpeedDps : 0.0F;
        snapshot.feedback_torque_nm      = yawControlFeedback.torque_nm;
        snapshot.output_enabled          = outputRequested;
        snapshot.command_torque_nm       = outputRequested ? yawMotor->MIT_controller.ref_torque : 0.0F;
        snapshot.position_loop_torque_nm = outputRequested ? yawLqi.PositionCurrent() : 0.0F;
        snapshot.speed_loop_torque_nm    = outputRequested ? yawLqi.SpeedCurrent() : 0.0F;
        if constexpr (kYawPositionMode)
        {
            const float motorToHeadingSign = kYawMotorToHeadingSign *
                                             ((usingOdometry || yawStabilizing) ? kChassisGimbalFrameYawSign : 1.0F);
            snapshot.position_loop_torque_nm *= motorToHeadingSign;
            snapshot.speed_loop_torque_nm    *= motorToHeadingSign;
        }
        snapshot.tx_attempts = yawMotor->tx_enqueue_attempts;
        snapshot.tx_failures = yawMotor->tx_enqueue_failures;
        taskENTER_CRITICAL();
        yawControlSnapshot = snapshot;
        taskEXIT_CRITICAL();
    }

    void PublishAimPitchControlSnapshot()
    {
        if (aimpitchMotor == nullptr)
            return;
        serialTasks::AxisSnapshot snapshot{};
        snapshot.encoder = {
            .raw              = aimControlFeedback.raw_angle,
            .seen             = aimControlFeedback.angle_initialized,
            .last_update_tick = aimControlFeedback.last_update_tick
        };
        const bool outputRequested   = OutputRequested(*aimpitchMotor);
        const float zeroOffsetDeg    = aimUnfoldedReference.Active() ? aimUnfoldedReference.ZeroTotalDeg() : 0.0F;
        snapshot.position_actual_deg = aimControlFeedback.total_angle_deg - zeroOffsetDeg;
        snapshot.position_target_deg = (aimSysIdActive
                                            ? aimSysIdTargetDeg
                                            : (aim_pitchTarget.Ready()
                                                   ? aim_pitchTarget.Target()
                                                   : aimControlFeedback.total_angle_deg)) - zeroOffsetDeg;
        snapshot.speed_actual_dps        = aimControlFeedback.speed_dps;
        snapshot.speed_target_dps        = outputRequested ? aimControlTargetSpeedDps : 0.0F;
        snapshot.feedback_torque_nm      = aimControlFeedback.torque_nm;
        snapshot.output_enabled          = outputRequested;
        snapshot.command_torque_nm       = outputRequested ? aimpitchMotor->MIT_controller.ref_torque : 0.0F;
        const bool usingLadrc            = aimSysIdUseLadrc && aim_pitchLadrc.IsConfigured();
        snapshot.position_loop_torque_nm = outputRequested
                                               ? (usingLadrc ? aim_pitchLadrc.PositionOutput() : aim_pitchLqi.PositionCurrent())
                                               : 0.0F;
        snapshot.speed_loop_torque_nm    = outputRequested
                                               ? (usingLadrc ? aim_pitchLadrc.SpeedOutput() : aim_pitchLqi.SpeedCurrent())
                                               : 0.0F;
        snapshot.tx_attempts             = aimpitchMotor->tx_enqueue_attempts;
        snapshot.tx_failures             = aimpitchMotor->tx_enqueue_failures;
        taskENTER_CRITICAL();
        aim_pitchControlSnapshot = snapshot;
        taskEXIT_CRITICAL();
    }

    void PublishFoldingPitchControlSnapshot()
    {
        if (foldingpitchMotor == nullptr)
            return;
        serialTasks::AxisSnapshot snapshot;
        snapshot.encoder = {.raw = foldingControlFeedback.raw_angle, .seen = foldingControlFeedback.angle_initialized,
                            .last_update_tick = foldingControlFeedback.last_update_tick};
        const bool enabled           = OutputRequested(*foldingpitchMotor);
        snapshot.position_actual_deg = foldingControlFeedback.total_angle_deg;
        snapshot.position_target_deg = folding_pitchTarget.Ready()
                                           ? folding_pitchTarget.Target()
                                           : foldingControlFeedback.total_angle_deg;
        snapshot.speed_actual_dps        = foldingControlFeedback.speed_dps;
        snapshot.speed_target_dps        = enabled ? foldingControlTargetSpeedDps : 0.0F;
        snapshot.feedback_torque_nm      = foldingControlFeedback.torque_nm;
        snapshot.output_enabled          = enabled;
        snapshot.command_torque_nm       = enabled ? foldingpitchMotor->MIT_controller.ref_torque : 0.0F;
        snapshot.position_loop_torque_nm = enabled ? folding_pitchLqi.PositionCurrent() : 0.0F;
        snapshot.speed_loop_torque_nm    = enabled ? folding_pitchLqi.SpeedCurrent() : 0.0F;
        snapshot.tx_attempts             = foldingpitchMotor->tx_enqueue_attempts;
        snapshot.tx_failures             = foldingpitchMotor->tx_enqueue_failures;
        taskENTER_CRITICAL();
        folding_pitchControlSnapshot = snapshot;
        taskEXIT_CRITICAL();
    }

    /** @brief 发布底盘状态，底盘只接收车体指令和实测云台状态。 */
    void PublishChassisState(const rc::RC_Data_s& remote, bool outputAllowed, bool visionAimAllowed)
    {
        const uint32_t now       = osKernelGetTickCount();
        const uint32_t frequency = osKernelGetTickFreq();
        if (angleMath::Fresh(now, lastChassisPublishTick, 10U, frequency))
            return;
        lastChassisPublishTick       = now;
        const bool outputEnabled = outputAllowed && safety::ShouldOutput();
        const auto mode = robot::SelectChassisMode(remote, outputEnabled);
        const bool runRequested = mode != chassis::Mode::Disabled;
        // 折叠锁止 Yaw 回正期间无法通过云台跟随带动底盘旋转；切换为底盘直控偏航，保持左杆平移 + 右杆转向与展开态同向。
        const bool foldedDirectSteer = runRequested && foldAlignment.locked &&
                                       (mode == chassis::Mode::GimbalFrame || mode == chassis::Mode::WorldFrame);
        const auto publishedMode = foldedDirectSteer && mode == chassis::Mode::GimbalFrame
                                       ? chassis::Mode::NoFollow
                                       : mode;
        float          vx            = 0.0F,
                       vy            = 0.0F,
                       yawDps        = 0.0F;
        if (runRequested)
        {
            const bool gimbalFrame    = publishedMode == chassis::Mode::GimbalFrame ||
                                        publishedMode == chassis::Mode::Spin;
            const auto forwardChannel = gimbalFrame ? kChassisFollowForwardChannel : kChassisForwardChannel;
            const auto leftChannel    = gimbalFrame ? kChassisFollowLeftChannel : kChassisLeftChannel;

            const float forward = CommandDeadband(rc::Normalize(remote.channels[forwardChannel])) * kChassisForwardSign;
            const float left = CommandDeadband(rc::Normalize(remote.channels[leftChannel])) * kChassisLeftSign;
            const float speedScale = chassis::TranslationStickScale(std::hypot(forward, left),
                publishedMode == chassis::Mode::Spin) * kChassisMotionLimits.max_translation_mps;
            vx = forward * speedScale;
            vy = left * speedScale;
            if (foldedDirectSteer)
            {
                yawDps = CommandDeadband(rc::Normalize(remote.channels[0])) *
                         kYawStickToHeadingSign * kChassisGimbalFrameYawSign * kChassisFollowConfig.max_yaw_dps;
            }
        }
        if (chassisCommandPublisher != nullptr)
        {
            chassis::Command command{};
            //TODO:可以用Q10编码
            command.com_vx_mmps  = QuantizeCommand(vx, 1000.0F);
            command.com_vy_mmps  = QuantizeCommand(vy, 1000.0F);
            command.com_yaw_ddps = QuantizeCommand(yawDps, 10.0F);
            command.mode         = static_cast<uint8_t>(publishedMode);
            command.sequence     = ++chassisCommandSequence;
            (void)PubPushMessageAt(chassisCommandPublisher, &command, now);
        }
        if (chassisSafetyPublisher != nullptr)
        {
            chassis::SafetyState state{};
            if (outputEnabled)
                state.flags |= chassis::kSafetyOutputEnabled;
            if (rc::IsOnline())
                state.flags |= chassis::kSafetyRcOnline;
            if (safety::IsEStopped())
                state.flags |= chassis::kSafetyEStopped;
            if (safety::SWDDown())
                state.flags |= chassis::kSafetySwitchDown;
            if (runRequested)
                state.flags |= chassis::kSafetyRunRequested;
            state.sequence = ++chassisSafetySequence;
            (void)PubPushMessageAt(chassisSafetyPublisher, &state, now);
        }
        if (feederCommandPublisher != nullptr)
        {
            const bool    allowed = outputEnabled && rc::AboveLowPosition(remote.channels[4]);
            feeder::Trigger trigger = feeder::Trigger::Stop;
            if (visionAimAllowed)
            {
                // 自瞄模式：拨弹盘由视觉 0x10 帧的 fire_flag 控制；视觉失效立即停止。
                const auto visionState = vision::LatestAimState();
                trigger = feederRequest.UpdateVision(
                    allowed && visionState.gimbal_fresh && visionState.track_active,
                    shoot::FeedPermitted(), visionState.fire_flag);
            }
            else
            {
                // 手动模式：CH6 低档=单发，高档=连发，中位保持上一次模式；SWA 仍负责开火。
                static bool singleShotMode = false;
                const float fireModeStick  = rc::Normalize(remote.channels[5]);
                if (fireModeStick < 0.0F)
                    singleShotMode = true;
                else if (fireModeStick > 0.0F)
                    singleShotMode = false;

                trigger = feederRequest.Update(allowed, shoot::FeedPermitted(), remote.CH7_SWA_e, singleShotMode);
            }
            feeder::Command feederCommand{trigger};
            (void)PubPushMessageAt(feederCommandPublisher, &feederCommand, now);//发送开火命令
        }
        if (yawFollowPublisher != nullptr)
        {
            chassis::YawFollowState state{};
            state.sequence       = ++yawFollowSequence;
            state.version        = chassis::kYawFollowVersion;
            state.encoder_age_ms = angleMath::AgeMs(now, yawControlFeedback.last_update_tick, frequency);
            state.imu_age_ms     = angleMath::AgeMs(now, yawControlAttitude.tick, frequency);
            if (yawMotor != nullptr && kYawAngleLimits.calibrated && yawControlFeedback.angle_initialized &&
                angleMath::Fresh(now, yawControlFeedback.last_update_tick, kYawEncoderTimeoutMs, frequency))
            {
                state.relative_yaw_cdeg = QuantizeCommand(
                    angleMath::Wrap180(YawRelativeHeadingFromEncoder(yawControlFeedback.raw_angle)), 100.0F);
                state.flags             |= chassis::kYawFollowEncoderValid;
            }
            if (yawControlAttitude.valid && yawControlAttitude.heading_valid &&
                angleMath::Fresh(now, yawControlAttitude.tick, kYawAttitudeTimeoutMs, frequency) &&
                std::fabs(yawControlAttitude.heading_rate_dps) <= 3276.7F)
            {
                state.world_yaw_rate_ddps = QuantizeCommand(yawControlAttitude.heading_rate_dps, 10.0F);
                state.flags               |= chassis::kYawFollowInertialValid;
            }
            if (outputAllowed && yawStabilizing && yawMotor != nullptr &&
                OutputRequested(*yawMotor) && !yawMotor->enable_pending &&
                FeedbackSnapshot(*yawMotor).state == DM_STATE_ENABLE)
                state.flags |= chassis::kYawFollowStabilized;
            const float relativeRate = yawControlFeedback.speed_dps * kYawMotorToHeadingSign *
                                       kChassisGimbalFrameYawSign;
            if (mode == chassis::Mode::GimbalFrame && yawControlRequested && yawPositionTarget.Ready() &&
                (state.flags & chassis::kYawFollowRequiredFlags) == chassis::kYawFollowRequiredFlags &&
                std::isfinite(yawControlAttitude.heading_deg) && std::fabs(relativeRate) <= 3276.7F)
            {
                // 同一帧携带惯性实测和惯性目标，避免把轮速积分的零点混入 IMU 坐标。
                state.world_yaw_cdeg = QuantizeCommand(angleMath::Wrap180(yawControlAttitude.heading_deg), 100.0F);
                state.relative_rate_ddps = QuantizeCommand(relativeRate, 10.0F);
                state.target_world_yaw_cdeg = QuantizeCommand(angleMath::Wrap180(yawPositionTarget.Target()), 100.0F);
                state.flags |= chassis::kYawFollowInertialTarget;
            }
            else if (mode == chassis::Mode::GimbalFrame && yawFollowOdometryEpoch != 0U &&
                yawControlRequested && yawPositionTarget.Ready())
            {
                state.target_world_yaw_cdeg = QuantizeCommand(angleMath::Wrap180(yawFollowTargetDeg), 100.0F);
                state.odometry_epoch = yawFollowOdometryEpoch;
                state.flags |= chassis::kYawFollowHeadingTargetValid;
            }
            (void)PubPushMessageAt(yawFollowPublisher, &state, now);
        }
    }

    /** @brief 上电先用模式帧请求反馈，软件输出状态保持 MOTOR_STOP。 */
    struct StartupFeedback
    {
        DMMotorInstance* motor{};
        const char* name{};
        uint32_t feedbackBeforeEnable{};
        std::optional<uint32_t> lastAttempt;
        bool enableQueued{};
        bool ready{};
        bool enqueueFailureLogged{};

        bool Poll(uint32_t retryTicks)
        {
            if (motor == nullptr)
                return true;

            bool enqueueFailed = false;
            taskENTER_CRITICAL();
            const bool isYaw = motor == yawMotor;
            auto& lastTx = isYaw ? lastYawEnableAttempt : lastAttempt;
            const uint32_t now = osKernelGetTickCount();
            const bool fresh = motor->rx_init_flag != 0 &&
                               now - motor->measure.last_update_tick <= motor->feedback_timeout_ms;
            if (ready && !fresh)
            {
                ready = false;
                enableQueued = false;
                DMMotorStop(motor);
            }
            if (ready)
            {
                taskEXIT_CRITICAL();
                return true;
            }
            const bool retryDue = !lastTx || now - *lastTx >= retryTicks;
            const uint32_t sequence = motor->feedback_sequence;
            if (enableQueued && fresh && sequence != feedbackBeforeEnable)
                ready = true;
            else if (retryDue)
            {
                lastTx = now;
                // 只接受使能帧成功入队后解码的新鲜反馈。
                if (!enableQueued)
                    feedbackBeforeEnable = sequence;
                // 清错帧由 DMMotorEnableForFeedback 在使能帧前统一发送。
                if (DMMotorEnableForFeedback(motor))
                {
                    enableQueued = true;
                    enqueueFailureLogged = false;
                }
                else
                {
                    enqueueFailed = !enqueueFailureLogged;
                    enqueueFailureLogged = true;
                }
            }
            taskEXIT_CRITICAL();
            if (enqueueFailed)
                LOGERROR("[gimbal] %s startup enable enqueue failed", name);
            return ready;
        }
    };

    /** @brief 云台控制任务：读取遥控器、更新三轴目标，并推进 DM MIT 发送。 */
    void Task(void*)
    {
        const uint32_t frequency   = osKernelGetTickFreq();
        const uint32_t dwellTicks  = (kFoldYawDwellMs * frequency + 999U) / 1000U;
        osDelay(5U);
        DMMotorClearError(aimpitchMotor);
        DMMotorClearError(foldingpitchMotor);
        if constexpr (!kEnableYaw)
            DMMotorClearError(yawMotor);
        osDelay(2U);

        //TODO:StartupFeedback和DMMotorEnableForFeedback和DMMotorEnable冗余
        StartupFeedback yawStartup{.motor = kEnableYaw ? yawMotor : nullptr, .name = "yaw"};
        StartupFeedback aimStartup{.motor = kEnableAimPitch ? aimpitchMotor : nullptr, .name = "aimpitch"};
        StartupFeedback foldingStartup{.motor = kEnableFoldingPitch ? foldingpitchMotor : nullptr, .name = "foldingpitch"};
        const uint32_t periodTicks = std::max<uint32_t>(
            1U, static_cast<uint32_t>(std::lround(kGimbalControlPeriodS * static_cast<float>(frequency))));
        const uint32_t yawStartupRetryTicks =
            static_cast<uint32_t>((static_cast<uint64_t>(frequency) * kYawStartupRetryMs + 999U) / 1000U);
        uint32_t lastTick = osKernelGetTickCount();
        for (;;)
        {
            const uint32_t now  = osKernelGetTickCount();
            float          dt_s = static_cast<float>(now - lastTick) / static_cast<float>(frequency);
            lastTick            = now;
            // 调度被长时间占用时不使用异常 dt, 避免积分项和微分项出现尖峰。
            if (dt_s <= 0.0F)
                dt_s = kGimbalControlPeriodS;

            //time是否可信
            const bool timingValid = dt_s <= kGimbalMaxDtS;
            if (!timingValid)
                dt_s = kGimbalMaxDtS;

            //获取遥控快照
            const auto remote        = rc::Snapshot();
            const bool outputAllowed = timingValid
            // &&
            //                            rc::IsOnline() && safety::ShouldOutput()
            ;
            const bool yawOutputAllowed = kEnableYaw && outputAllowed && safety::ShouldOutput() &&
                                          remote.CH10_SWD_e == rc::CH_SW_Status_c::UP;

            //对命令归一化
            const float yawStick   = rc::Normalize(remote.channels[0]); //yaw摇杆值
            const float pitchStick = rc::Normalize(remote.channels[1]); //pitch摇杆值

            if (yawOdometrySubscriber != nullptr)
                (void)SubGetMessageWithTick(yawOdometrySubscriber, &yawOdometry, &yawOdometryTick);
            const auto chassisMode = robot::SelectChassisMode(remote, yawOutputAllowed);
            const auto foldCommand = FoldSelection(remote);
            const auto folding = foldingpitchMotor ? FeedbackSnapshot(*foldingpitchMotor) : AxisFeedback{};
            const bool freshFold = foldingpitchMotor && folding.angle_initialized &&
                                   osKernelGetTickCount() - folding.last_update_tick <=
                                       foldingpitchMotor->feedback_timeout_ms;
            const auto nearPreset = [&](std::optional<uint16_t> raw)
            {
                return freshFold && raw &&
                       std::abs(MotorEncoderDelta(*raw, folding.raw_angle)) <= kFoldUnlockToleranceCounts;
            };
            const bool wasLocked = foldAlignment.locked;
            foldAlignment.Select(foldCommand, nearPreset(kFoldingPitchFoldedRaw),
                                 nearPreset(kFoldingPitchUnfoldedRaw) &&
                                     std::fabs(folding.speed_dps) <= kPitchSettledSpeedDps);
            if (wasLocked != foldAlignment.locked)
                yawPositionTarget.Reset();
            const bool visionAimAllowed = kEnableVisionGimbalControl && visionAimEnabled && !foldAlignment.locked &&
                                          remote.CH9_SWC_e == rc::CH_SW_Status_c::MIDDLE;
            const bool yawReady = yawStartup.Poll(yawStartupRetryTicks);
            if (yawReady)
            {
                if constexpr (kYawPositionMode)
                    UpdateYawPosition(yawOutputAllowed, chassisMode, visionAimAllowed, yawStick, dt_s);
            }
            else
            {
                yawStabilizing = false;
                yawControlRequested = false;
                yawFollowOdometryEpoch = 0U;
                yawManualStickActive = false;
                yawControlTargetSpeedDps = 0.0F;
                if (yawMotor != nullptr)
                    yawControlFeedback = FeedbackSnapshot(*yawMotor);
            }

            foldAlignment.Update(
                yawReady && yawOutputAllowed && yawControlRequested && kYawAngleLimits.calibrated,
                YawFoldHeadingErrorDeg(yawControlFeedback.raw_angle, kChassisGimbalFrameOffsetDeg,
                                       kChassisGimbalFrameYawSign),
                yawControlFeedback.speed_dps, yawControlFeedback.last_update_tick,
                dwellTicks, kFoldYawToleranceDeg, kFoldYawSettledDps, kFoldYawAbortDeg);
            const bool aimReady = aimStartup.Poll(yawStartupRetryTicks);
            const bool foldingReady = foldingStartup.Poll(yawStartupRetryTicks);
            if (aimReady || foldingReady)
                UpdatePitchAxes(foldCommand, outputAllowed && safety::ShouldOutput(), visionAimAllowed, pitchStick,
                                dt_s);
            else
            {
                aimSysIdActive = false;
                if (aimpitchMotor != nullptr)
                    aimControlFeedback = FeedbackSnapshot(*aimpitchMotor);
                if (foldingpitchMotor != nullptr)
                    foldingControlFeedback = FeedbackSnapshot(*foldingpitchMotor);
            }

            // 周期发送MIT控制帧，并检查使能后的反馈状态。
            DMMotorTask();
            if constexpr (kYawPositionMode)
            {
                if (yawControlRequested && yawMotor != nullptr && !OutputRequested(*yawMotor))
                {
                    yawFaultLatched = true;
                    yawStabilizing  = false;
                    yawFollowOdometryEpoch = 0U;
                    yawManualStickActive = false;
                    yawPositionTarget.Reset();
                    yawLqi.Reset();
                }
            }
            if constexpr (InfantryInitialization::ENABLE_INTERBOARD)
                PublishChassisState(remote, outputAllowed, visionAimAllowed);
            PublishYawControlSnapshot();
            PublishAimPitchControlSnapshot();
            PublishFoldingPitchControlSnapshot();

            const uint32_t next = now + periodTicks;
            if (static_cast<int32_t>(next - osKernelGetTickCount()) > 0)
                osDelayUntil(next);
            else
                osDelay(periodTicks);
        }
    }
    // 仅保存编码器遥测使用的原始字段，四个布尔标志共用末尾的 4 字节。
    struct RawEncoderAxisState
    {
        float    total_position_rad{};
        float    velocity_rad_s{};
        float    feedback_torque_nm{};
        float    command_torque_nm{};
        float    position_loop_torque_nm{};
        float    speed_loop_torque_nm{};
        float    target_deg{};
        uint32_t last_update_tick{};
        uint32_t tx_attempts{};
        uint32_t tx_failures{};
        bool     reverse{};
        bool     enabled{};
        bool     angle_initialized{};
        bool     target_valid{};
    };
    static_assert(sizeof(RawEncoderAxisState) == 44U);

    /** @brief 仅在临界区内拷贝原始状态，不做角度换算或浮点运算。 */
    RawEncoderAxisState CaptureRawEncoderAxisState(const DMMotorInstance* motor, const LQIController& lqi,
                                                   const MotorAngleTarget& target)
    {
        RawEncoderAxisState raw{};
        if (motor == nullptr)
            return raw;

        const int epoch             = motor->rx_init_flag;
        raw.total_position_rad      = motor->measure.total_position;
        raw.velocity_rad_s          = motor->measure.velocity;
        raw.feedback_torque_nm      = motor->measure.torque;
        raw.last_update_tick        = motor->measure.last_update_tick;
        raw.angle_initialized       = epoch != 0;
        raw.reverse                 = motor->motor_reverse_flag == MOTOR_DIRECTION_REVERSE;
        raw.enabled                 = OutputRequested(*motor);
        raw.command_torque_nm       = raw.enabled ? motor->MIT_controller.ref_torque : 0.0F;
        raw.position_loop_torque_nm = raw.enabled ? lqi.PositionCurrent() : 0.0F;
        raw.speed_loop_torque_nm    = raw.enabled ? lqi.SpeedCurrent() : 0.0F;
        raw.tx_attempts             = motor->tx_enqueue_attempts;
        raw.tx_failures             = motor->tx_enqueue_failures;
        raw.target_valid            = raw.enabled && target.Ready() && target.Epoch() == static_cast<uint32_t>(epoch);
        raw.target_deg              = target.Target();
        return raw;
    }

    /** @brief 在临界区外还原单圈角度和目标位置，减少关中断时间。 */
    serialTasks::AxisSnapshot BuildEncoderAxisSnapshot(const RawEncoderAxisState& raw, uint16_t zeroRaw)
    {
        serialTasks::AxisSnapshot axis{};
        axis.encoder                = {
            .raw              = PhysicalEncoderRaw(raw.total_position_rad, raw.reverse),
            .seen             = raw.angle_initialized,
            .last_update_tick = raw.last_update_tick
        };
        axis.feedback_torque_nm      = raw.feedback_torque_nm;
        axis.speed_actual_dps        = raw.velocity_rad_s * kRadToDeg;
        axis.output_enabled          = raw.enabled;
        axis.command_torque_nm       = raw.command_torque_nm;
        axis.position_loop_torque_nm = raw.position_loop_torque_nm;
        axis.speed_loop_torque_nm    = raw.speed_loop_torque_nm;
        axis.tx_attempts             = raw.tx_attempts;
        axis.tx_failures             = raw.tx_failures;
        if (raw.angle_initialized)
        {
            const float positionDeg = static_cast<float>(MotorEncoderDelta(zeroRaw, axis.encoder.raw)) *
                                      (360.0F / 8192.0F) * (raw.reverse ? -1.0F : 1.0F);
            axis.position_actual_deg = positionDeg;
            if (raw.target_valid)
                axis.position_target_deg = raw.target_deg - raw.total_position_rad * kRadToDeg + positionDeg;
        }
        return axis;
    }
} // namespace

void gimbal::Update()
{
    // 控制逻辑集中在云台任务中执行; 保留此入口供后续由统一调度器调用。
}

serialTasks::GimbalControlSnapshot gimbal::GetEncoderSnapshot()
{
    serialTasks::GimbalControlSnapshot snapshot{};
    snapshot.control_tick = osKernelGetTickCount();

    taskENTER_CRITICAL();
    const RawEncoderAxisState aimRaw =
        CaptureRawEncoderAxisState(aimpitchMotor, aim_pitchLqi, aim_pitchTarget);
    const RawEncoderAxisState foldingRaw =
        CaptureRawEncoderAxisState(foldingpitchMotor, folding_pitchLqi, folding_pitchTarget);
    const uint16_t aimZeroRaw = aimUnfoldedReference.Active() ? aimUnfoldedReference.ZeroRaw() : kAimPitchZeroRaw;
    snapshot.yaw = yawControlSnapshot;
    taskEXIT_CRITICAL();

    snapshot.aim_pitch     = BuildEncoderAxisSnapshot(aimRaw, aimZeroRaw);
    snapshot.folding_pitch = BuildEncoderAxisSnapshot(foldingRaw, kFoldingPitchZeroRaw);
    return snapshot;
}

serialTasks::AxisSnapshot gimbal::GetYawControlSnapshot() //若要打印电机数据,Robot.cpp调用这个函数
{
    taskENTER_CRITICAL();
    const auto snapshot = yawControlSnapshot;
    taskEXIT_CRITICAL();
    return snapshot;
}

serialTasks::AxisSnapshot gimbal::GetAimPitchControlSnapshot() //或者这个小pitch
{
    taskENTER_CRITICAL();
    const auto aimpitchsnapshot = aim_pitchControlSnapshot;
    taskEXIT_CRITICAL();
    return aimpitchsnapshot;
}

serialTasks::AxisSnapshot gimbal::GetFoldingPitchMotorFeedbackSnapshot() //或者这个大pitch
{
    taskENTER_CRITICAL();
    const auto foldingpitchsnapshot = folding_pitchControlSnapshot;
    taskEXIT_CRITICAL();
    return foldingpitchsnapshot;
}

void gimbal::Init()
{
    if (taskHandle != nullptr)
        return;

    MIT_Init_Config_s yawConfig = MakeMotorConfig(
        kYawCanHandle, dm4310, kYawMotorMasterId, kYawMotorFeedbackId,
        kYawMotorReverse);
    yawConfig.control_period_ticks = kYawCanPeriodTicks;
    yawConfig.wait_for_initial_feedback = true;
    MIT_Init_Config_s aimpitchConfig = MakeMotorConfig(
        kPitchCanHandle, dm4310, kAimPitchMotorMasterId, kAimPitchMotorFeedbackId,
        kAimPitchMotorReverse);
    aimpitchConfig.protocol_limits.position_min = -kAimPitchProtocolPmaxRad;
    aimpitchConfig.protocol_limits.position_max = kAimPitchProtocolPmaxRad;
    aimpitchConfig.wait_for_initial_feedback = true;
    MIT_Init_Config_s foldingpitchConfig = MakeMotorConfig(
        kPitchCanHandle, dm4340, kFoldingPitchMotorMasterId,
        kFoldingPitchMotorFeedbackId,
        kFoldingPitchMotorReverse
        );
    foldingpitchConfig.wait_for_initial_feedback = true;

    if constexpr (kEnableYaw || kReadYawEncoder)
        yawMotor = MITMotorInit(&yawConfig);
    if constexpr (kEnableAimPitch)
        aimpitchMotor = MITMotorInit(&aimpitchConfig);
    if constexpr (kEnableFoldingPitch)
        foldingpitchMotor = MITMotorInit(&foldingpitchConfig);
    if (((kEnableYaw || kReadYawEncoder) && yawMotor == nullptr) ||
        (kEnableAimPitch && aimpitchMotor == nullptr) || (kEnableFoldingPitch && foldingpitchMotor == nullptr))
        Error_Handler();

    if constexpr (kEnableYaw)
    {
        InitializeLqi("yaw", kYawLqiModel, kYawLqiConfig, yawLqi, kYawLqiGainSource);
        (void)yawSysIdHarness.SyncLadrcConfig(ReadYawSysIdConfig(), kGimbalControlPeriodS, kGimbalTorqueLimitNm, yawLadrc);
        yawSysIdStatus = yawSysIdHarness.CurrentStatus();
    }
    if constexpr (kEnableAimPitch)
    {
        InitializeLqi("aimpitch", kAimPitchLqiModel, kAimPitchLqiConfig, aim_pitchLqi, kAimPitchLqiGainSource);
        (void)aimSysIdHarness.SyncLadrcConfig(ReadSysIdConfig(), kGimbalControlPeriodS, kAimPitchTorqueLimitNm, aim_pitchLadrc);
        aimSysIdStatus = aimSysIdHarness.CurrentStatus();
    }
    if constexpr (kEnableFoldingPitch)
        InitializeLqi("foldingpitch", kFoldingPitchLqiModel, kFoldingPitchLqiConfig, folding_pitchLqi,
                      kFoldingPitchLqiGainSource);

    if constexpr (InfantryInitialization::ENABLE_INTERBOARD)
    {
        const bool commandTopic = interboard::RegisterTxTopic(
            chassis::kCommandTopicId, chassis::kCommandTopicName,
            sizeof(chassis::Command));
        if (commandTopic)
            chassisCommandPublisher = PubRegister(chassis::kCommandTopicName, sizeof(chassis::Command));
        else
            LOGERROR("[gimbal] chassis command TX topic registration failed");

        const bool safetyTopic = interboard::RegisterTxTopic(
            chassis::kSafetyTopicId, chassis::kSafetyTopicName,
            sizeof(chassis::SafetyState));
        if (safetyTopic)
            chassisSafetyPublisher = PubRegister(chassis::kSafetyTopicName, sizeof(chassis::SafetyState));
        else
            LOGERROR("[gimbal] chassis safety TX topic registration failed");

        const bool followTopic = interboard::RegisterTxTopic(chassis::kYawFollowTopicId,
                                                             chassis::kYawFollowTopicName,
                                                             sizeof(chassis::YawFollowState),
                                                             chassis::kYawFollowTxMaxAgeMs);
        if (followTopic)
            yawFollowPublisher = PubRegister(chassis::kYawFollowTopicName, sizeof(chassis::YawFollowState));
        else
            LOGERROR("[gimbal] yaw follow TX topic registration failed");

        if constexpr (!kChassisWheelTestEnabled)
        {
            if (interboard::RegisterRxTopic(chassis::kYawOdometryTopicId, chassis::kYawOdometryTopicName,
                                            sizeof(chassis::YawOdometry), chassis::kYawFollowRxMaxAgeMs))
                yawOdometrySubscriber = SubRegister(chassis::kYawOdometryTopicName, sizeof(chassis::YawOdometry));
            if (yawOdometrySubscriber == nullptr)
                LOGERROR("[gimbal] yaw odometry RX topic registration failed");
        }

        const bool feederTopic = interboard::RegisterTxTopic(feeder::kCommandTopicId,
                                                             feeder::kCommandTopicName, sizeof(feeder::Command));
        if (feederTopic)
            feederCommandPublisher = PubRegister(feeder::kCommandTopicName, sizeof(feeder::Command));
        else
            LOGERROR("[gimbal] feeder command TX topic registration failed");

        if (chassisCommandPublisher == nullptr || chassisSafetyPublisher == nullptr ||
            yawFollowPublisher == nullptr || feederCommandPublisher == nullptr)
            LOGERROR("[gimbal] chassis publishers registration incomplete");
    }

    taskHandle = osThreadNew(Task, nullptr, &taskAttrs);
    if (taskHandle == nullptr)
        Error_Handler();
}
