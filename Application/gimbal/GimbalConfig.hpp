/**
 * @file GimbalConfig.hpp
 * @brief 云台 yaw/pitch 轴的硬件分配与控制参数。
 *
 */

#ifndef INFANTRY_H723_GIMBAL_CONFIG_HPP
#define INFANTRY_H723_GIMBAL_CONFIG_HPP

#include <algorithm>
#include <cstdint>
#include <optional>

#include "RobotConfig.hpp"
#include "algorithm/angle_math.h"
#include "fdcan.h"
#include "main.h"
#include "../../Modules/algorithm/LQI/lqi.h"
#include "algorithm/LQI/lqi_config.h"
#include "motor/target.h"

/**
 * @brief
 *
 * 核对清单 (以下取值需与实车接线一致, 猜错会导致电机不转或抖动):
 *   1. FDCAN1 接 yaw，FDCAN2 接双摩擦轮，FDCAN3 接两根 pitch 轴；
 *      双板通信当前关闭 (RobotConfig.hpp)。
 *   2. DM 电机的 master_id 是 MIT 命令 ID，can_id 是反馈帧 CAN ID，两者不能混用。
 *      下列反馈 ID 仍沿用原接线记录，必须根据达妙调试助手重新核对。
 *   3. 转向: 若某轴转动方向相反, 把对应电机的 Reverse 配置置 true。
 *   4. 两轴使用 LQI 转矩控制；Manual 直接填写 K，BootSolve 须填写实车离散模型与 Q/R。
 */

/** @brief 云台电机按轴绑定到实际接线的 FDCAN 控制器。 */
inline FDCAN_HandleTypeDef* const kYawCanHandle   = &hfdcan1;
inline FDCAN_HandleTypeDef* const kPitchCanHandle = &hfdcan3;

/** @brief 两轴 LQI 运动使能；pitch 保留行程方向保护。 */
inline constexpr bool kEnableYaw          = true;
inline constexpr bool kEnableAimPitch     = true;
inline constexpr bool kEnableFoldingPitch = true; // 注册电机并接收反馈，运动须通过限位和目标校验。

/** @brief 独立于 yaw 运动使能保留编码器采集；禁用运动后仍可打印反馈。 */
inline constexpr bool kReadYawEncoder = true;

/** @brief 读取零位时只注册两轴反馈并发送零转矩，不执行云台运动；标定完成后才能关闭。 */

/** @brief DM MIT 命令 ID 与反馈 CAN ID；必须按实车配置核对。 */
// Yaw 在 FDCAN1，两根 Pitch 在 FDCAN3；不同总线可以使用相同的反馈 ID。
inline constexpr uint32_t kYawMotorMasterId            = 1U;
inline constexpr uint32_t kAimPitchMotorMasterId       = 3U;
inline constexpr uint32_t kFoldingPitchMotorMasterId   = 6U;
inline constexpr uint32_t kYawMotorFeedbackId          = 0x2U;
inline constexpr uint32_t kAimPitchMotorFeedbackId     = 0x2U;
inline constexpr uint32_t kFoldingPitchMotorFeedbackId = 0x7U;

static_assert(kYawMotorMasterId >= 1U && kYawMotorMasterId <= 15U &&
              kAimPitchMotorMasterId >= 1U && kAimPitchMotorMasterId <= 15U &&
              kFoldingPitchMotorMasterId >= 1U && kFoldingPitchMotorMasterId <= 15U,
              "DM MIT master ID must be in [1, 15]");
static_assert(kAimPitchMotorMasterId != kFoldingPitchMotorMasterId &&
              kAimPitchMotorFeedbackId != kFoldingPitchMotorFeedbackId,
              "DM command/feedback IDs must be unique on the same bus");

/** @brief 电机安装方向: 置 true 表示该轴输出与期望方向相反。 */
inline constexpr bool kYawMotorReverse          = true;
inline constexpr bool kAimPitchMotorReverse     = false;
inline constexpr bool kFoldingPitchMotorReverse = false;


/**
 * @brief 位置模式请求；标定模式保留该配置，但禁止两轴运动。
 *  开启前先记录物理零位的 13 位编码器值，并实测相对零位的可动角度。
 */
inline constexpr bool kYawPositionMode          = true;  // 与 pitch 一样使用位置目标，松杆保持。
inline constexpr bool kGimbalUseExamenFeedback  = false; // 小 Pitch 手动模式使用编码器闭环。
inline constexpr bool kYawUseExamenDuringSpin    = InfantryInitialization::ENABLE_EXAMEN_IMU;
inline constexpr bool kYawUseExamenInGimbalFrame = InfantryInitialization::ENABLE_EXAMEN_IMU;
// 视觉自瞄 0x10 接管云台 Yaw / 小 Pitch 跟踪总开关（不影响摩擦轮/发射机构）。
inline constexpr bool  kEnableVisionGimbalControl          = InfantryInitialization::ENABLE_VISION_COMM;
inline constexpr float kYawVisionAccelFeedforwardNmPerDps2 = 0.0010F;
inline constexpr float kAimPitchVisionAccelScale           = 1.00F;
inline constexpr float kAimPitchVisionCoulombNm            = 0.04F;
inline constexpr float kAimPitchVisionViscousNmPerDps      = 0.0060F;
inline constexpr bool kAimPitchPositionMode     = true;  // 当前使用 LQI 位置目标；松杆保持。
inline constexpr bool kFoldingPitchPositionMode = true;

/**
 * @brief EXAMEN接入的时候对云台的修正参数
 * @todo: 手动确认逻辑编码器角度增加时 EXAMEN pitch 的变化方向。+1 同向，-1 反向，0 保持编码器手动模式。
 *
 */
inline constexpr int   kPlatformMotorToPitchSign        = +1;   //电机角度增大时对地俯仰的同/反向
inline constexpr float kPlatformPitchKp                 = 0.25F; // 电机角度修正 / 对地俯仰误差（真实 1:1 角度，避免 200 Hz IMU 相位滞后起振）
inline constexpr float kPlatformMaxCorrectionDeg        = 10.0F;// 单次修正量限幅
inline constexpr float kPlatformPitchToleranceDeg       = 0.5F;//容差
inline constexpr float kPlatformMaxFoldingPitchErrorDeg = 4.0F;//
inline constexpr bool  kAimPitchLevelWithExamen         = InfantryInitialization::ENABLE_EXAMEN_IMU;
inline constexpr float kAimPitchLevelImuDeg             = 0.0F; // 平台水平时的 EXAMEN 俯仰读数。
inline constexpr float kAimPitchLevelTrimDeg            = 5.0F; // 相对编码器预设的最大水平微调量（真实角度）。
inline constexpr int   kPitchUnfoldedToleranceCounts    = 12;//展开的到位容差
inline constexpr float kPitchSettledSpeedDps            = 2.0F;
static_assert(kPlatformMotorToPitchSign >= -1 && kPlatformMotorToPitchSign <= 1);

/**
 * @brief 各轴物理零位和用于软件限位的编码器计数。
 *  非连续轴的行程必须落在零点 ±180 度内；跨越多圈需另配绝对位置传感器。
 * @fixme 根据机械安装确定
 */
inline constexpr uint16_t kAimPitchZeroRaw     = 893U;
inline constexpr uint16_t kFoldingPitchZeroRaw = 0U;
inline constexpr uint16_t kPitchTopRaw         = 120U;
inline constexpr uint16_t kPitchBottomRaw      = 1490U;
inline constexpr uint16_t kYawZeroRaw          = 4392U; // 配合 180° 安装偏角使跟随正前方对应 raw = 296。

/** @brief 上、下实测顶点各向行程内留 7° 保护区；保护区内仅允许向水平零位方向运动。
 * @todo 等装车
 */
inline constexpr float kAimPitchLimitMarginDeg      = 7.0F;
inline constexpr bool  kAimPitchTravelLimitsEnabled = false;

inline constexpr float kAimPitchTopDeg =
    (static_cast<int32_t>(kPitchTopRaw) - kAimPitchZeroRaw) * (360.0F / 8192.0F);
inline constexpr float kAimPitchBottomDeg =
    (static_cast<int32_t>(kPitchBottomRaw) - kAimPitchZeroRaw) * (360.0F / 8192.0F);
static_assert(!kAimPitchTravelLimitsEnabled ||
              (kAimPitchTopDeg > -180.0F && kAimPitchTopDeg + kAimPitchLimitMarginDeg < 0.0F &&
               kAimPitchBottomDeg < 180.0F && kAimPitchBottomDeg - kAimPitchLimitMarginDeg > 0.0F),
              "Aim pitch travel must contain the reference zero after applying the margins");

inline constexpr MotorAngleLimits kYawAngleLimits{
    .calibrated = true, .continuous = true, .zero_raw = kYawZeroRaw
};
// continuous 选择不限制角度的编码器位置环，机械行程仍以实物为准。
inline constexpr MotorAngleLimits kAimPitchAngleLimits{
    .calibrated = true,
    .continuous = !kAimPitchTravelLimitsEnabled,
    .zero_raw   = kAimPitchZeroRaw,
    .min_deg    = (kAimPitchMotorReverse ? -kAimPitchBottomDeg : kAimPitchTopDeg) + kAimPitchLimitMarginDeg,
    .max_deg    = (kAimPitchMotorReverse ? -kAimPitchTopDeg : kAimPitchBottomDeg) - kAimPitchLimitMarginDeg
};
// 小 Pitch DM4310 (CAN ID 0x3) 在达妙调试助手中设为 PMAX = 3.14159 (单圈 ±π)，须与协议解码严格同步。
inline constexpr float    kAimPitchProtocolPmaxRad = 3.14159F;
// 小 Pitch 展开沿编码器递减方向运行（实测水平 0° 展开位 2760、折叠位 4580，行程约 80.0°），折叠沿同一行程反向运行。
inline constexpr uint16_t kAimPitchFoldedRaw       = 4580U;
inline constexpr uint16_t kAimPitchUnfoldedRaw     = 2760U;
static_assert(kAimPitchProtocolPmaxRad > 0.0F && kAimPitchFoldedRaw < 8192U &&
              kAimPitchUnfoldedRaw < 8192U && kAimPitchFoldedRaw != kAimPitchUnfoldedRaw);

/** @brief 展开态以展开到位角为 0° 基准，并以 EXAMEN IMU 真实俯仰角将手控俯仰限制在 ±30° 内（1:1 直驱）。 */
inline constexpr bool  kAimPitchUnfoldedLimitsEnabled = true;
inline constexpr float kAimPitchUnfoldedMinDeg        = -30.0F;
inline constexpr float kAimPitchUnfoldedMaxDeg        = 30.0F;
inline constexpr float kAimPitchMotorDegPerImuDeg     = 1.0F;
static_assert(kAimPitchUnfoldedMinDeg < 0.0F && kAimPitchUnfoldedMaxDeg > 0.0F &&
              kAimPitchUnfoldedMinDeg > -85.0F && kAimPitchUnfoldedMaxDeg < 85.0F &&
              kAimPitchMotorDegPerImuDeg > 0.0F);

// 折叠轴的两个目标使用遥测的单圈编码器值（0..8191）。
inline constexpr std::optional<uint16_t> kFoldingPitchFoldedRaw   = 1379U;
inline constexpr std::optional<uint16_t> kFoldingPitchUnfoldedRaw = 7671U;

// 与位置环使用同一套相对零位的有符号角度。折叠和展开的计数顺序不固定。
// 断电后折叠轴可能在重力下朝任意一侧倒下，外扩足够恢复余量（仍远离 ±180° 单圈跳变点）以支持重新上电自动回位展开。
inline constexpr float kFoldingPitchUnfoldedMarginDeg = 55.0F;
inline constexpr float kFoldingPitchFoldedMarginDeg   = 45.0F;
inline constexpr float kFoldingPitchCountToDeg        = 360.0F / 8192.0F;
inline constexpr float kFoldingPitchFoldedDeg         =
    MotorEncoderDelta(kFoldingPitchZeroRaw, kFoldingPitchFoldedRaw.value_or(0U)) * kFoldingPitchCountToDeg;
inline constexpr float kFoldingPitchUnfoldedDeg =
    MotorEncoderDelta(kFoldingPitchZeroRaw, kFoldingPitchUnfoldedRaw.value_or(0U)) * kFoldingPitchCountToDeg;
inline constexpr float kFoldingPitchMinDeg =
    std::min(kFoldingPitchFoldedDeg, kFoldingPitchUnfoldedDeg) - kFoldingPitchUnfoldedMarginDeg;
inline constexpr float kFoldingPitchMaxDeg =
    std::max(kFoldingPitchFoldedDeg, kFoldingPitchUnfoldedDeg) + kFoldingPitchFoldedMarginDeg;

inline constexpr MotorAngleLimits kFoldingPitchAngleLimits{
    .calibrated = kFoldingPitchFoldedRaw.has_value() && kFoldingPitchUnfoldedRaw.has_value(),
    .continuous = false,
    .zero_raw   = kFoldingPitchZeroRaw,
    .min_deg    = kFoldingPitchMotorReverse ? -kFoldingPitchMaxDeg : kFoldingPitchMinDeg,
    .max_deg    = kFoldingPitchMotorReverse ? -kFoldingPitchMinDeg : kFoldingPitchMaxDeg,
};
static_assert(!kFoldingPitchAngleLimits.calibrated ||
              (kFoldingPitchZeroRaw < 8192U && *kFoldingPitchFoldedRaw < 8192U &&
               *kFoldingPitchUnfoldedRaw < 8192U && kFoldingPitchMinDeg > -180.0F && kFoldingPitchMaxDeg < 180.0F),
              "Folding encoder presets and travel must fit within half a turn of the reference zero");

//如果开启偏航位置模式 (kYawPositionMode=true)，则必须配置好偏航角度限制
static_assert(!kEnableYaw || !kYawPositionMode || kYawAngleLimits.continuous ||
              (kYawAngleLimits.calibrated && kYawAngleLimits.zero_raw < 8192U &&
               kYawAngleLimits.min_deg > -180.0F && kYawAngleLimits.max_deg < 180.0F &&
               kYawAngleLimits.min_deg < kYawAngleLimits.max_deg),
              "Yaw position mode requires measured travel or confirmed continuous rotation");

/** @brief 位置模式下摇杆打满时目标角度的最大变化率，单位度每秒。 */
inline constexpr float kYawTargetRateDps      = 360.0F; // 与 pitch 一致。
inline constexpr float kAimPitchTargetRateDps = 300.0F; // 真实 1:1 俯仰角速度，300°/s。

// 自动折叠/展开的目标推进限速。全行程约 78.5°，指令用时约 0.40 s，余量留给电机跟踪。
inline constexpr float kAimPitchPresetRateDps        = 196.0F;
inline constexpr float kAimPitchLevelRateDps         = 20.0F; // 端点 IMU 水平微调最大推进速率，避免阶跃起振。
inline constexpr float kFoldingPitchTargetRateDps    = 230.0F;
inline constexpr float kFoldingPitchRecoveryRateDps  = 120.0F; // 断电倒下后从行程外拉回展开/折叠端的柔和恢复速度。
// 折叠前先将 Yaw 沿最短弧回正至车体正前方并停稳，再放行大小 Pitch 折叠；放行后带迟滞锁存防反作用力抖动误急停。
inline constexpr float    kFoldYawToleranceDeg        = 2.0F;
inline constexpr float    kFoldYawSettledDps          = 8.0F;
inline constexpr float    kFoldYawAbortDeg            = 8.0F;
inline constexpr uint32_t kFoldYawDwellMs             = 30U;
inline constexpr int      kFoldUnlockToleranceCounts  = 45; // 约 2.0°，避免大 Pitch 机械静摩擦阻止展开后解锁 Yaw。

// 方向已经过 kYawMotorReverse 处理；+1 表示逻辑正转使平台在俯视图中逆时针转动。
// 必须实测该符号以及 EXAMEN 的安装方向，两者使用同一右手坐标系。
inline constexpr float kYawMotorToHeadingSign  = 1.0F;

inline float YawRelativeHeadingFromEncoder(uint16_t rawAngle)
{
    const float direction = (kYawMotorReverse ? -1.0F : 1.0F) * kYawMotorToHeadingSign;
    return MotorEncoderDelta(kYawZeroRaw, rawAngle) * (360.0F / 8192.0F) * direction;
}

/** @brief 计算相对车体正前方（含安装偏角）的有符号航向偏差，单位度，与 Yaw 电机逻辑角同向。 */
inline float YawFoldHeadingErrorDeg(uint16_t rawAngle, float frameOffsetDeg, float frameYawSign)
{
    return angleMath::Wrap180(YawRelativeHeadingFromEncoder(rawAngle) + frameOffsetDeg * frameYawSign);
}
inline constexpr float kYawStickToHeadingSign  = 1.0F;
// EXAMEN 航向角到俯视逆时针航向的符号，取决于传感器安装方向。
inline constexpr float kExamenYawToHeadingSign = 1.0F;
inline constexpr float kYawMaxTargetLeadDeg    = 45.0F; // 放宽至 ±45°，防止强外力冲击拖偏 Yaw 目标零位。
inline constexpr float kYawStickAccelDps2      = 2600.0F; // 推杆/变向目标角速度斜坡加速度上限 (°/s²)，消除阶跃力矩激励 13.5 Hz 悬臂折叠臂。
inline constexpr float kYawBrakeAccelDps2      = 2600.0F; // 松杆平滑刹停目标规划减速度 (°/s²)，兼顾干脆刹停与 13.5 Hz 折叠臂防抽振。

/**
 * @brief 是否要求 EXAMEN 姿态在线；台架未接 IMU 时置 false。
 * @note false 时各轴可按以下方式进行无姿态反馈的台架调试：
 *       无有效姿态时，aim pitch 用编码器位置环，折叠轴可按预设运动，停用对地俯仰保持；
 *       底盘跟随因惯性标志无效而保持停止。接回 EXAMEN 后应改回 true。
 */
inline constexpr bool     kRequireExamenAttitude = false;
// EXAMEN 航向/角速度超时；传感器按 200Hz 输出。
inline constexpr uint32_t kYawAttitudeTimeoutMs  = 20U;
inline constexpr uint32_t kYawEncoderTimeoutMs   = 20U;
inline constexpr uint32_t kYawCanPeriodTicks     = 2U; // 1 kHz RTOS tick，Yaw 发帧周期 2 ms（500 Hz）。
inline constexpr uint32_t kYawStartupRetryMs    = 500U; // 等待首帧反馈期间的清错和使能重试周期。
static_assert(kYawMotorToHeadingSign == 1.0F || kYawMotorToHeadingSign == -1.0F);
static_assert(kYawStickToHeadingSign == 1.0F || kYawStickToHeadingSign == -1.0F);
static_assert(kExamenYawToHeadingSign == 1.0F || kExamenYawToHeadingSign == -1.0F);
static_assert(kYawZeroRaw < 8192U && kYawMaxTargetLeadDeg > 0.0F && kYawMaxTargetLeadDeg < 180.0F &&
              kYawStickAccelDps2 > 0.0F && kYawBrakeAccelDps2 > 0.0F);

/** @brief 备用 yaw 速度测试参数；当前位置模式不使用这两个参数。 */
inline constexpr float kYawSpeedTestMaxDps        = 60.0F;
inline constexpr float kYawSpeedTestTorqueLimitNm = 2.0F;

/** @brief 云台控制周期及转矩限幅；Yaw/小 Pitch 使用 DM4310 协议峰值 ±10 N·m，大 Pitch 使用 DM4340 ±25 N·m（TMAX=28）。 */
inline constexpr float kGimbalControlPeriodS      = 0.001F;
inline constexpr float kGimbalTorqueLimitNm       = 10.0F; // Yaw DM4310 短时峰值 / MIT 协议量程 ±10 N·m
inline constexpr float kYawMitKd                  = 2.50F; // Yaw 退化为编码器/里程计闭环时的 20 kHz 电机端阻尼 N·m/(rad/s)
inline constexpr float kYawInertialMitKd          = 0.80F; // Yaw 同位 20 kHz 电机端无源阻尼（直接耗散 13.5 Hz 折叠大臂双质量扭转模态且保持 4.8 Hz 底盘解耦）
inline constexpr float kYawInertialSpeedGainNmPerDps = 0.035F; // Yaw EXAMEN A2 陀螺非同位天钩阻尼 N·m/(°/s)（提供 0~6 Hz 对地阻尼并避开 13.5 Hz 非同位正反馈区）
inline constexpr float kAimPitchTorqueLimitNm     = 10.0F; // 小 Pitch DM4310 手控/自瞄峰值 ±10 N·m
inline constexpr float kAimPitchPresetTorqueLimitNm = 4.0F;  // 小 Pitch 折叠/展开预设过程安全转矩上限
inline constexpr float kAimPitchPresetMitKd         = 0.65F; // 小 Pitch 折叠/展开与端点调平电机端 20 kHz 无源阻尼 N·m/(rad/s)
inline constexpr float kFoldingPitchTorqueLimitNm   = 25.0F; // 大 Pitch DM4340 峰值限幅（驱动器 TMAX 已设为 ±28 N·m）
inline constexpr float kFoldingPitchMitKd           = 1.60F; // 电机端 20 kHz 零延迟抗冲击阻尼 N·m/(rad/s)
static_assert(kGimbalTorqueLimitNm > 0.0F && kGimbalTorqueLimitNm <= 10.0F &&
              kYawMitKd >= 0.0F && kYawMitKd <= 5.0F &&
              kYawInertialMitKd >= 0.0F && kYawInertialMitKd <= 5.0F &&
              kYawInertialSpeedGainNmPerDps >= 0.0F && kYawInertialSpeedGainNmPerDps <= 0.10F &&
              kAimPitchTorqueLimitNm > 0.0F && kAimPitchTorqueLimitNm <= 10.0F &&
              kAimPitchPresetTorqueLimitNm > 0.0F && kAimPitchPresetTorqueLimitNm <= kAimPitchTorqueLimitNm &&
              kAimPitchPresetMitKd >= 0.0F && kAimPitchPresetMitKd <= 5.0F &&
              kFoldingPitchTorqueLimitNm > 0.0F && kFoldingPitchTorqueLimitNm <= 28.0F &&
              kFoldingPitchMitKd >= 0.0F && kFoldingPitchMitKd <= 5.0F);
// 过障平台小 Pitch 的两项重力补偿（±28° IMU 全行程实测拟合：-0.60*cos + 0.36*sin N·m），均设为 0 关闭补偿。
inline constexpr float kAimPitchHorizontalTorqueNm  = -0.60F;
inline constexpr float kAimPitchGravitySineTorqueNm = 0.36F;
static_assert(kAimPitchHorizontalTorqueNm > -kAimPitchTorqueLimitNm &&
              kAimPitchHorizontalTorqueNm < kAimPitchTorqueLimitNm &&
              kAimPitchGravitySineTorqueNm > -kAimPitchTorqueLimitNm &&
              kAimPitchGravitySineTorqueNm < kAimPitchTorqueLimitNm);

/** @brief 小 Pitch LADRC 默认参数（真实 1:1 角度单位：实测 b0≈5000 °/(s²·N·m)，等效刚度 1.81 N·m/deg，高频阻尼由 20 kHz 电机端 mit_kd=1.25 承担并回灌观测器）。 */
inline constexpr bool  kAimPitchUseLadrcByDefault     = true;
inline constexpr float kAimPitchLadrcOmegaCRadS       = 95.0F;
inline constexpr float kAimPitchLadrcOmegaORadS       = 100.0F;
inline constexpr float kAimPitchLadrcB0               = 5000.0F;
inline constexpr float kAimPitchLadrcDisturbanceLimit = 6000.0F; // ±1.2 N·m 等效扰动抗饱和限幅，消除残差并杜绝强冲击积分反扑。
inline constexpr float kAimPitchLadrcTdMaxSpeedDps    = 330.0F;
inline constexpr float kAimPitchLadrcTdMaxAccelDps2   = 4000.0F; // 约 66% 峰值力矩，满杆松手 ~75 ms 干脆刹停且无超调。
inline constexpr float kAimPitchLadrcMitKd             = 1.25F;
static_assert(kAimPitchLadrcOmegaCRadS > 0.0F && kAimPitchLadrcOmegaORadS > 0.0F &&
              kAimPitchLadrcOmegaORadS * kGimbalControlPeriodS <= 0.25F &&
              kAimPitchLadrcB0 > 0.0F && kAimPitchLadrcDisturbanceLimit > 0.0F &&
              kAimPitchLadrcTdMaxSpeedDps >= 0.0F && kAimPitchLadrcTdMaxAccelDps2 >= 0.0F &&
              kAimPitchLadrcMitKd >= 0.0F);

/** @brief 单次控制周期允许的最大 dt, 超过则认为调度异常并跳过本次输出。 */
inline constexpr float kGimbalMaxDtS = 0.05F;

/**
 * @brief pitch/yaw LQI 参数；Manual 使用手填 K，BootSolve 根据模型和 Q/R 求解 K。
 *  当前手填模式不依赖 A/B、Q/R，不执行启动求解；全零 K 会被拒绝。
 *       积分上下限为零，待整定后填写。
 *       实时输出直接作为 DM MIT 转矩指令，单位 N·m；原 PID 参数已不参与两轴控制。
 */
enum class GimbalLqiGainSource
{
    Manual,
    BootSolve
};

inline constexpr auto kAimPitchLqiGainSource     = GimbalLqiGainSource::Manual;
inline constexpr auto kFoldingPitchLqiGainSource = GimbalLqiGainSource::Manual;
inline constexpr auto kYawLqiGainSource          = GimbalLqiGainSource::Manual;

/*
    参数		        物理含义	数值直觉
    k_angle	    0.1	    扭转弹簧刚度：偏差 1° 时输出 0.1 N·m 的纠正转矩	10° → 1 N·m；30° → 3 N·m 达到限幅；0.5 N·m 的重力负载会留下 5° 静差
    k_speed	    0.01	粘性阻尼：电机转得越快，反向制动转矩越大；反馈用的是实际速度，不是误差微分	60°/s → 0.6 N·m；120°/s → 1.2 N·m
    k_integral	0.01    消除静差：对持续存在的角度误差随时间累加转矩，补偿重力、摩擦、线束扭力	1° 误差持续 10 s → z=10 → 贡献 0.1 N·m

    参数	    	含义
    q_angle		求解时对角度误差的惩罚权重，越大越追求跟得紧
    q_speed		对速度的惩罚，越大越抑制运动、越“肉”
    q_integral	对积分状态的惩罚，越大越快消静差、也越容易超调
    r_current	对控制量(转矩)的惩罚，越大越省力、增益越低、响应越慢

    参数                             含义
    output_min_a/max_a              转矩饱和，单位实际是 N·m。超过后输出被削平，条件积分抗饱和同时生效
    integral_min_deg_s/max_deg_s    积分状态的限幅，0 表示禁用积分；
*/
//pitch 独立 LQI 增益（真实 1:1 角度单位；阻尼主由 20 kHz 电机端 mit_kd 承担，避免 CAN+fbw=40Hz 相位滞后激发 25 Hz 抖振）。
inline constexpr LQI_Init_Config_s kAimPitchLqiConfig{
    .k_angle            = 0.35F,
    .k_speed            = 0.005F,
    .k_integral         = 0.10F,
    .q_angle            = 0.04F,
    .q_speed            = 0.000278F,
    .q_integral         = 0.01F,
    .r_current          = 0.5F,
    .sample_period_s    = kGimbalControlPeriodS,
    .output_min_a       = -kAimPitchTorqueLimitNm,
    .output_max_a       = kAimPitchTorqueLimitNm,
    .integral_min_deg_s = -2.5F,
    .integral_max_deg_s = 2.5F
};

inline constexpr LQI_Init_Config_s kFoldingPitchLqiConfig{
    .k_angle            = 2.20F,
    .k_speed            = 0.050F,
    .k_integral         = 0.90F,
    .q_angle            = 0.04F,
    .q_speed            = 0.000278F,
    .q_integral         = 0.01F,
    .r_current          = 0.5F,
    .sample_period_s    = kGimbalControlPeriodS,
    .output_min_a       = -kFoldingPitchTorqueLimitNm,
    .output_max_a       = kFoldingPitchTorqueLimitNm,
    .integral_min_deg_s = -4.0F,
    .integral_max_deg_s = 4.0F
};

// yaw 配置（针对 13.5 Hz 悬臂折叠臂双质量辨识模型：同位阻尼 kYawInertialMitKd = 0.80 + 适度非同位天钩阻尼 0.035 + k_angle = 0.80，
// 退化为编码器/里程计闭环时保持 k_speed = 0.012 + kYawMitKd = 2.50 避开 25 Hz 抖振；小幅抗饱和积分最大 ±0.6 N·m 消除静摩擦静差）；
inline constexpr LQI_Init_Config_s kYawLqiConfig{
    .k_angle            = 0.80F,
    .k_speed            = 0.012F,
    .k_integral         = 0.20F,
    .q_angle            = 0.12F,
    .q_speed            = 0.000278F,
    .q_integral         = 0.01F,
    .r_current          = 1.0F,
    .sample_period_s    = kGimbalControlPeriodS,
    .output_min_a       = -kGimbalTorqueLimitNm,
    .output_max_a       = kGimbalTorqueLimitNm,
    .integral_min_deg_s = -3.0F,
    .integral_max_deg_s = 3.0F
};

// 仅 yaw 正常位置模式使用；相对电机转速的微弱轴承粘性前馈，单位 N·m/(度/秒)。
inline constexpr float kYawTargetSpeedFeedforwardNmPerDps = 0.0015F;
static_assert(kYawTargetSpeedFeedforwardNmPerDps >= 0.0F &&
              kYawTargetSpeedFeedforwardNmPerDps <= kGimbalTorqueLimitNm / kYawTargetRateDps);

/**
 * @brief LQI 的实车离散模型入口；A/B 全零表示尚未辨识，求解器会拒绝。
 * @note

 *		 填写角度/速度模型 x[k+1]=A*x[k]+B*T[k]，输入转矩单位 N·m。
 *       模型状态与转矩须采用电机方向处理后的逻辑坐标。
 *       仅 BootSolve 模式每次上电求解一次；占位模型或求解失败时对应轴禁止输出。
 *       Manual 模式忽略模型，直接使用上面的 K。
 * @todo 在BootSolve模式下填写A/B
 * @note
 *		 A11：当前角度对下一时刻角度的影响。
 *		 A12：当前速度让角度变化多少。
 *		 A21：当前角度对下一时刻速度的影响，例如回复力。
 *		 A22：速度保留多少，反映惯性与阻尼的作用。
 *		 B1：转矩对下一时刻角度的影响。
 *		 B2：转矩对下一时刻速度的影响。
 */
inline constexpr LQI_Model_s kAimPitchLqiModel{
    .a = {}, .b = {}, .sample_period_s = kGimbalControlPeriodS
};
inline constexpr LQI_Model_s kFoldingPitchLqiModel{
    .a = {}, .b = {}, .sample_period_s = kGimbalControlPeriodS
};
inline constexpr LQI_Model_s kYawLqiModel{
    .a = {}, .b = {}, .sample_period_s = kGimbalControlPeriodS
};

/** @brief 上电单次增益求解的迭代上限与收敛阈值。 */
inline constexpr LQI_Solver_Options_s kGimbalLqiSolverOptions{};

static_assert(kAimPitchPositionMode, "Pitch LQI requires position targets");
static_assert(kYawPositionMode || kYawLqiGainSource == GimbalLqiGainSource::Manual,
              "Yaw speed-only test requires manual gains");
static_assert(kYawSpeedTestTorqueLimitNm > 0.0F && kYawSpeedTestTorqueLimitNm <= kGimbalTorqueLimitNm,
              "Yaw speed test current limit must remain within the gimbal current limit");

#endif // INFANTRY_H723_GIMBAL_CONFIG_HPP
