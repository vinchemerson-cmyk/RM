//
// Created by 19923 on 2026/10/24.
//

#ifndef INFANTRY_H723_CHASSISCONFIG_H
#define INFANTRY_H723_CHASSISCONFIG_H
#include "chassis_control.h"
#include "chassis_follow.h"
#include "fdcan.h"
#include "stm32h7xx_hal_fdcan.h"
#include "../../Modules/algorithm/PID/pid.h"
#include "motor/dji/dji.h"
#include "rc/rc.h"
#include "feeder_control.h"

// 底盘电机所在的物理CAN控制器，不是某个电调的ID；总线中若存在同指令分组的其他电机，
// 必须统一发送，不能让多个任务分别打包同一帧并互相覆盖其他电机的槽位。
inline constexpr FDCAN_HandleTypeDef* const kChassisCanHandle = &hfdcan1; // 下板 CAN1：四轮 M3508。
inline constexpr FDCAN_HandleTypeDef* const kFeederCanHandle  = &hfdcan3; // 下板 CAN3：拨弹盘 M2006，与四轮物理隔离。
// C610 协议（说明书第 7-8 页）：反馈帧 = 0x200 + 电调ID；控制帧按 ID 分两组，
// ID 1..4 走标识符 0x200 的 DATA[0..7]，ID 5..8 走 0x1FF 的 DATA[0..7]。
// 0x203 = 电调ID 3 → 反馈帧 0x203，控制帧 0x200 的 DATA[4:5]（高字节在前）。
// 若要改为 0x1FF 帧，把此值换成 0x205..0x208，并把电调 ID 设为对应的 5..8。
inline constexpr uint32_t          kFeederFeedbackId = 0x203U; // 实测: 拨弹电调 ID = 3
inline constexpr bool              kFeederReverse    = false;
inline constexpr feeder::Config    kFeederControlConfig{};
inline constexpr PID_Init_Config_s kFeederSpeedPid{
    .kp           = 20.0F, .ki              = 5.0F, .kd = 0.0F,
    .output_min   = -8000.0F, .output_max   = 8000.0F,
    .integral_min = -3000.0F, .integral_max = 3000.0F,
};

/*
 * //error
 */
inline constexpr PID_Init_Config_s kFeederAnglePid{
    .kp           = 0.2F, .ki                                    = 0.5F, .kd = 0.0F,
    .output_min   = -kFeederControlConfig.speed_rpm * feeder::kRpmToDegPerSec,
    .output_max   = kFeederControlConfig.speed_rpm * feeder::kRpmToDegPerSec,
    .integral_min = -10.0F, .integral_max                        = 200.0F,
};

// 原设计为实物参数确认开关；当前chassis.cpp把校验入口注释了，因此此值暂不参与运行拦截。
// 它与电机enabled不同：硬件确认是配置条件，enabled是某个控制周期的软件输出状态。
inline constexpr bool kChassisHardwareConfirmed = true;

/** @brief 单轮电机及传动配置；与下方几何参数数组使用相同轮序。 */
struct ChassisWheelHardware
{
    DJI::Motor_Type_e type{DJI::MOTOR_TYPE_NONE}; // 必须填写实际型号，默认NONE不是一台可用电机。
    uint32_t          feedback_id{};              // MCU接收电机反馈的标准帧ID；M3508/M2006通常为0x201..0x208，0表示未填。
    bool              reverse{};                  // true统一反转该电机的反馈和输出，使逻辑正轮速符合drive_direction_deg。
    float             gear_ratio{};               // 转子速度/输出轴速度；例如19:1填写19，不能把轮径或拨盘槽数填在这里。
    float             current_gain{1.0F};           // 限幅前的电流指令倍率，包含速度 PI 和电流前馈。
    PID_Init_Config_s speed_pi{};                  // 转子速度 °/s 输入，输出为电调电流指令码。
};

inline constexpr float kChassisWheelCurrentLimitRaw = 12288.0F; // C620 转矩电流指令限幅 ±15 A（释放重载左后轮加速裕量）。
inline constexpr float kChassisMotorSpeedLimitRpm = 7882.35F; // 由原轮轴 500 rpm 上限换算的转子限速。
inline constexpr float kChassisDriveReduction = 268.0F / 17.0F;
inline constexpr float kChassisWheelRadiusM = 0.0765F;
inline constexpr float kChassisWheelSpeedLimitDps = 6.0F * kChassisMotorSpeedLimitRpm / kChassisDriveReduction;
inline constexpr float kChassisWheelCurrentFeedforwardA = 0.16F;
inline constexpr float kChassisWheelCurrentFeedforwardMinDps = 1.0F;
inline constexpr float kC620CurrentCommandPerAmp = 16384.0F / 20.0F;

// FL、FR、BL、BR；同总线同指令帧必须由本任务独占发送
// 四个条目都必须填实物数据；当前空条目会值初始化为NONE/0/false/0，不是自动分配电调ID。
inline constexpr std::array<ChassisWheelHardware, chassis::kWheelCount>
kChassisWheels{
    //todo:
    {
        {
            //FL左前
            .type        = DJI::M3508,
            .feedback_id = 0x201,
            .reverse     = true,
            .gear_ratio  = kChassisDriveReduction,
            .current_gain = 1.00F,
            .speed_pi    = {
                .kp = 2.0F, .ki = 3.5F, .kd = 0.0F,
                .output_min = -kChassisWheelCurrentLimitRaw, .output_max = kChassisWheelCurrentLimitRaw,
                .integral_min = -4500.0F, .integral_max = 4500.0F,
            },
        },
        {
            //FR右前
            .type        = DJI::M3508,
            .feedback_id = 0x204,
            .reverse     = false,
            .gear_ratio  = kChassisDriveReduction,
            .current_gain = 1.15F,
            .speed_pi    = {
                .kp = 2.0F, .ki = 3.5F, .kd = 0.0F,
                .output_min = -kChassisWheelCurrentLimitRaw, .output_max = kChassisWheelCurrentLimitRaw,
                .integral_min = -4500.0F, .integral_max = 4500.0F,
            },
        },
        {
            //BL左后
            .type        = DJI::M3508,
            .feedback_id = 0x202,
            .reverse     = true,
            .gear_ratio  = kChassisDriveReduction,
            .current_gain = 1.55F,
            .speed_pi    = {
                .kp = 2.0F, .ki = 3.5F, .kd = 0.0F,
                .output_min = -kChassisWheelCurrentLimitRaw, .output_max = kChassisWheelCurrentLimitRaw,
                .integral_min = -4500.0F, .integral_max = 4500.0F,
            },
        },
        {
            //BR右后
            .type        = DJI::M3508,
            .feedback_id = 0x203,
            .reverse     = false,
            .gear_ratio  = kChassisDriveReduction,
            .current_gain = 1.10F,
            .speed_pi    = {
                .kp = 2.0F, .ki = 3.5F, .kd = 0.0F,
                .output_min = -kChassisWheelCurrentLimitRaw, .output_max = kChassisWheelCurrentLimitRaw,
                .integral_min = -4500.0F, .integral_max = 4500.0F,
            },
        }
    },
};

// 拨弹与四轮若落在同一条总线，重复 ID 会被 DJI_Motor_Init 拒绝注册，
// 并连带 chassis::Init() 返回 false 使 ChassisTask 不创建——整车底盘静默失能（仅 RTT 一行日志）。
// 当前两者分属 CAN3 / CAN1，ID 相同是允许的；断言只在二者共用一条总线时生效，
// 用于拦住"把总线改回同一条"这类改动。
inline constexpr bool FeederIdConflictsWithWheel()
{
    for (const auto& wheel : kChassisWheels)
        if (wheel.feedback_id == kFeederFeedbackId)
            return true;
    return false;
}
static_assert(kFeederFeedbackId >= 0x201U && kFeederFeedbackId <= 0x208U,
              "C610 feedback id must be 0x201..0x208, otherwise DjiResolveCommand fails and the motor is not registered");
static_assert(kFeederCanHandle != kChassisCanHandle || !FeederIdConflictsWithWheel(),
              "Feeder shares a CAN bus with a wheel and reuses its id; DJI_Motor_Init would reject it and ChassisTask would never start");


// 车体右手坐标系：x前、y左，俯视逆时针为正。下面每个坐标单位均为m。
// 目前±0.174表示轮心相对原点的位置；正负由轮位决定，尺寸数值仍须与实物核对。
inline constexpr std::array<chassis::WheelGeometry, chassis::kWheelCount>
kChassisGeometry{
    {
        { // 左前 FL
            .x_m                  = +0.174F,
            .y_m                  = +0.174F,
            .drive_direction_deg  = -45,
            .radius_m             = kChassisWheelRadiusM,
            .max_output_speed_dps = kChassisWheelSpeedLimitDps,
        },
        { // 右前 FR
            .x_m                  = +0.174F,
            .y_m                  = -0.174F,
            .drive_direction_deg  = 45,
            .radius_m             = kChassisWheelRadiusM,
            .max_output_speed_dps = kChassisWheelSpeedLimitDps,
        },
        { // 左后 BL
            .x_m                  = -0.174F,
            .y_m                  = +0.174F,
            .drive_direction_deg  = 45,
            .radius_m             = kChassisWheelRadiusM,
            .max_output_speed_dps = kChassisWheelSpeedLimitDps,
        },
        { // 右后 BR
            .x_m                  = -0.174F,
            .y_m                  = -0.174F,
            .drive_direction_deg  = -45,
            .radius_m             = kChassisWheelRadiusM,
            .max_output_speed_dps = kChassisWheelSpeedLimitDps,
        },
    }
};
// 这是整车的速度/加速度能力，不是某个电调的电流上限；空配置各项为0，不能用于有效规划。
inline constexpr chassis::MotionLimits
kChassisMotionLimits{
    // 轮缘线速度作为各方向共用的平移合速度上限。
    .max_translation_mps           = kChassisWheelRadiusM * kChassisWheelSpeedLimitDps * angleMath::kDegToRad,
    .max_yaw_dps                   = 720,
    .translation_acceleration_mps2 = 4.5F,
    .yaw_acceleration_dps2         = 720
};

// 连续自旋：yaw = kSpinBiasDps + kSpinAmplitudeDps * sin(2π f t)。
// 自旋和平移合成后，运动规划器按轮速上限统一缩放四轮目标。
inline constexpr float kSpinAmplitudeDps = 150.0F;
inline constexpr float kSpinBiasDps      = 350.0F;
inline constexpr float kSpinFrequencyHz  = 0.4F;

static_assert(kSpinAmplitudeDps >= 0.0F, "Spin amplitude must be non-negative");
static_assert(kSpinFrequencyHz > 0.0F, "Spin frequency must be positive");
static_assert(kSpinBiasDps >= kSpinAmplitudeDps,
              "Continuous spin bias must cover the amplitude");
static_assert(kSpinBiasDps + kSpinAmplitudeDps <= kChassisMotionLimits.max_yaw_dps,
              "Spin yaw exceeds chassis max yaw");

// 下标与 rc::RC_Data_s.channels 的轴顺序一致，手动偏航通道暂未配置。
inline constexpr unsigned kChassisForwardChannel = 3U;//车体系
inline constexpr unsigned kChassisLeftChannel    = 2U;
static_assert(kChassisForwardChannel < rc::CHANNEL_COUNT && kChassisLeftChannel < rc::CHANNEL_COUNT);

// 跟随时右摇杆瞄准，左摇杆平移；坐标系采用枪口系，在底盘板转换坐标。
inline constexpr unsigned              kChassisFollowForwardChannel = 3U;
inline constexpr unsigned              kChassisFollowLeftChannel    = 2U;
inline constexpr float kChassisGimbalFrameOffsetDeg = 180.0F;               // 跟随和自旋共用的云台前向安装偏角。
inline constexpr float kChassisGimbalFrameYawSign = -1.0F; // 上板相对 Yaw 正向到车体偏航正向。
static_assert(kChassisGimbalFrameYawSign == 1.0F || kChassisGimbalFrameYawSign == -1.0F);
inline constexpr chassis::FollowConfig kChassisFollowConfig{};
inline constexpr uint32_t              kChassisFollowImuTimeoutMs = 20U;
static_assert(kChassisFollowForwardChannel < rc::CHANNEL_COUNT && kChassisFollowLeftChannel < rc::CHANNEL_COUNT);
static_assert(kChassisFollowConfig.max_yaw_dps <= kChassisMotionLimits.max_yaw_dps);
static_assert(kChassisFollowConfig.acceleration_dps2 <= kChassisMotionLimits.yaw_acceleration_dps2);

// 右手系规定目标vx前正、vy左正、yaw逆时针正；下面的Sign只修正遥控输入方向。
// 三个系数相互独立，+1保留通道符号，-1反转；不能用它们补偿单轮电机安装错误。
inline constexpr float kChassisForwardSign = 1.0F;
inline constexpr float kChassisLeftSign    = -1.0F;
inline constexpr float kChassisYawSign     = 1.0F;

inline constexpr float    kChassisStickDeadband     = 0.03F;                     // 归一化幅值死区，0.03表示中位附近3%；须小于1。
inline constexpr uint32_t kChassisFeedbackTimeoutMs = 100U;                      // 单轮反馈达到该年龄即撤该轮输出，单位 ms。

// 四轮速度 PI 联调：车体系四方向定速阶跃，false 恢复正常解算。
inline constexpr bool  kChassisWheelTestEnabled = false;
inline constexpr float kChassisWheelTestSpeedDps = 360.0F; // 轮轴 °/s。
static_assert(kChassisWheelTestSpeedDps > 0.0F);

// 外置 IMU 观测超时。偏航纠偏仅在直通/不跟随模式且有运动请求时可参与逆解。
inline constexpr uint32_t kChassisExternalMotionTimeoutMs = 50U;
inline constexpr float kChassisYawRateCorrectionKp = 0.0F; // 0 关闭纠偏，观测仍可读取。
inline constexpr float kChassisMaxYawRateCorrectionDps = 10.0F;
static_assert(kChassisYawRateCorrectionKp >= 0.0F);
static_assert(kChassisMaxYawRateCorrectionDps > 0.0F &&
              kChassisMaxYawRateCorrectionDps <= kChassisMotionLimits.max_yaw_dps);

inline constexpr float kChassisControlPeriodS = 0.001F; // 标称控制周期1ms，单位s；实际dt由相邻tick计算。

inline constexpr float kChassisMaxDtS = 0.1F; // 可接受的实际dt上限，超过则停机；不是把异常dt裁成此值继续运动。

#endif //INFANTRY_H723_CHASSISCONFIG_H
