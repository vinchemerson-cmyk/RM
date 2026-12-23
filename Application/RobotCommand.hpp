//
// Created by 19923 on 2026/10/31.
//

#ifndef INFANTRY_H723_ROBOTCOMMAND_HPP
#define INFANTRY_H723_ROBOTCOMMAND_HPP
#include <cstdint>
#include <type_traits>


namespace chassis
{
    /** @brief 底盘运动模式；写入 Command::mode，发送/接收两侧必须使用同一数值。 */
    enum class Mode : std::uint8_t
    {
        Disabled     = 0,
        NoFollow     = 1,
        FollowGimbal = 2,
        Spin         = 3,
        Direct       = 4,
        GimbalFrame  = 5,
        WorldFrame   = 6,
    };

    /**
     * @brief 底盘速度指令；固定 10 字节，发送/接收两侧必须使用同一布局。
     * @note vx/vy 单位 mm/s；GimbalFrame、FollowGimbal 和 Spin 使用云台坐标，WorldFrame 使用地面坐标，其余使用车体坐标。
     *       yaw 为车体偏航角速度的十分之一（0.1 °/s），范围 ±3276.7 °/s，分辨率 0.1 °/s。
     *       mode 使用 chassis::Mode 的数值；reserved 必须置 0，保证显式布局。
     *       sequence 由发送侧递增，仅用于诊断丢帧；接收侧按本地到达时间判超时。
     *       两板均为小端 ARM，消息中心按原始字节复制，不做字节序转换。
     */
    struct Command
    {
        std::int16_t  com_vx_mmps{};
        std::int16_t  com_vy_mmps{};
        std::int16_t  com_yaw_ddps{};
        std::uint8_t  mode{};     // chassis::Mode
        std::uint8_t  reserved{}; // 显式填充，发送方必须置 0
        std::uint16_t sequence{};
    };

    static_assert(sizeof(Command) == 10U, "Chassis command layout must stay 10 bytes");
    static_assert(std::is_trivially_copyable_v<Command>, "Message center copies raw bytes");

    inline constexpr std::uint8_t  kCommandTopicId     = 1U; // 0 保留给板间心跳。
    inline char                    kCommandTopicName[] = "chassis/command";
    inline constexpr std::uint32_t kCommandTimeoutMs   = 100U;

    // 安全状态与速度指令分开传输：即使没有新的速度指令，云台板也要持续刷新安全状态。
    inline constexpr std::uint16_t kSafetyOutputEnabled = 1U << 0U; // 云台板 safety::ShouldOutput()
    inline constexpr std::uint16_t kSafetyRcOnline      = 1U << 1U; // 云台板 RC 在线
    inline constexpr std::uint16_t kSafetyEStopped      = 1U << 2U; // 云台板急停
    inline constexpr std::uint16_t kSafetySwitchDown    = 1U << 3U; // SWD==DOWN
    inline constexpr std::uint16_t kSafetyRunRequested  = 1U << 4U; // 底盘运行拨杆请求

    struct SafetyState
    {
        std::uint16_t flags{};
        std::uint16_t sequence{};
    };

    static_assert(sizeof(SafetyState) == 4U, "Chassis safety state layout must stay 4 bytes");
    static_assert(std::is_trivially_copyable_v<SafetyState>, "Message center copies raw bytes");

    inline constexpr std::uint8_t  kSafetyTopicId     = 2U;
    inline char                    kSafetyTopicName[] = "chassis/safety";
    inline constexpr std::uint32_t kSafetyTimeoutMs   = 100U;

    // 云台提供实测状态，底盘板自行计算跟随角速度和四轮运动学。
    struct YawFollowState
    {
        std::int16_t  relative_yaw_cdeg{};   // 上板编码器坐标，使用前需应用安装方向和偏角，0.01°。
        std::int16_t  world_yaw_rate_ddps{}; // 枪口实测惯性航向角速度，0.1°/s。
        std::uint16_t encoder_age_ms{};      // 发布时传感器年龄，不传跨板时钟。
        std::uint16_t imu_age_ms{};         // 姿态数据年龄（当前为 EXAMEN）
        std::uint16_t sequence{};
        std::uint8_t  flags{};
        std::uint8_t  version{};
        std::int16_t  target_world_yaw_cdeg{}; // 云台保持的对地目标航向，0.01°。
        std::uint16_t odometry_epoch{};        // 里程计目标的参考代号，惯性目标为 0。
        std::int16_t  world_yaw_cdeg{};        // EXAMEN 实测航向，0.01°。
        std::int16_t  relative_rate_ddps{};    // 已转换至底盘正方向的云台相对转速，0.1°/s。
    };

    static_assert(sizeof(YawFollowState) == 20U);
    static_assert(std::is_trivially_copyable_v<YawFollowState>);
    inline constexpr std::uint8_t kYawFollowEncoderValid  = 1U << 0U;
    inline constexpr std::uint8_t kYawFollowInertialValid = 1U << 1U;
    inline constexpr std::uint8_t kYawFollowStabilized    = 1U << 2U;
    inline constexpr std::uint8_t kYawFollowRequiredFlags =
        kYawFollowEncoderValid | kYawFollowInertialValid | kYawFollowStabilized;
    inline constexpr std::uint8_t  kYawFollowHeadingTargetValid = 1U << 3U;
    inline constexpr std::uint8_t  kYawFollowInertialTarget    = 1U << 4U;
    inline constexpr std::uint8_t  kYawFollowVersion           = 3U;
    inline constexpr std::uint8_t  kYawFollowTopicId           = 3U;
    inline char                    kYawFollowTopicName[]       = "gimbal/yaw_follow";
    inline constexpr std::uint32_t kYawFollowTimeoutMs         = 30U;
    inline constexpr std::uint32_t kYawFollowEncoderTimeoutMs  = 40U;
    inline constexpr std::uint32_t kYawFollowTxMaxAgeMs        = 10U;
    inline constexpr std::uint32_t kYawFollowRxMaxAgeMs        = 15U;
    // 给发送排队和总线传输预留年龄余量；接收后再按本板 ISR 到达时间累计年龄。
    inline constexpr std::uint32_t kYawFollowTransportMarginMs = 10U;

    // 下板发送四轮里程计；epoch=0 时航向和角速度无效。
    struct YawOdometry
    {
        std::int16_t  heading_cdeg{};  // 车体对地航向，逆时针正，0.01°。
        std::int16_t  rate_ddps{};     // 实测偏航角速度，0.1°/s。
        std::uint16_t epoch{};
        std::uint8_t  version{};
        std::uint8_t  reserved{};
    };

    static_assert(sizeof(YawOdometry) == 8U);
    static_assert(std::is_trivially_copyable_v<YawOdometry>);
    inline constexpr std::uint8_t  kYawOdometryTopicId = 5U;
    inline char                    kYawOdometryTopicName[] = "chassis/yaw_odometry";
    inline constexpr std::uint8_t  kYawOdometryVersion = 1U;
    inline constexpr std::uint32_t kYawOdometryPeriodMs = 10U;
    inline constexpr std::uint32_t kYawOdometryTimeoutMs = 30U;
}

namespace gimbal
{
    struct Command
    {
        std::int16_t  vx_mmps{};
        std::int16_t  vy_mmps{};
        std::int16_t  yaw_ddps{};
        std::uint16_t sequence{};

        std::uint8_t poweroff{};     //失能
        std::uint8_t NoFollow{};     //不跟随
        std::uint8_t FollowGimbal{}; //跟随
        std::uint8_t Spin{};         //小陀螺
    };

    inline constexpr std::uint8_t  kCommandTopicId     = 1U; // 0 保留给板间心跳。
    inline char                    kCommandTopicName[] = "chassis/command";
    inline constexpr std::uint32_t kCommandTimeoutMs   = 100U;

}

namespace feeder
{
    enum class Trigger : std::uint8_t
    {
        Stop = 0,
        Single,
        Continuous, // 保留旧线协议值 2，底盘收到后停机，禁止复用为其他动作。
        Burst50,   // 旧值 3、4 仅保留编号，收到即停。
        BurstHold,
        Ready = 5, // SWA UP，停机并允许下一次下拨。
        Run = 6,   // SWA DOWN，须先收到 Ready。
    };

    struct Command
    {
        Trigger trigger{Trigger::Stop};
    };

    static_assert(sizeof(Command) == 1U);

    inline constexpr std::uint8_t  kCommandTopicId     = 4U;
    inline char                    kCommandTopicName[] = "feeder/command";
    inline constexpr std::uint32_t kCommandTimeoutMs   = 100U;
}
#endif //INFANTRY_H723_ROBOTCOMMAND_HPP
