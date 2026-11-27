/** @file rc.h @brief 应用层遥控状态和访问接口。 */
#pragma once

#include <cstdint>

namespace rc
{
    inline constexpr std::uint8_t CHANNEL_COUNT = 6U;
    inline constexpr std::uint16_t CHANNEL_MIN = 172U;
    inline constexpr std::uint16_t CHANNEL_MAX = 1811U;
    inline constexpr std::uint16_t CHANNEL_CENTER = 1024U;
    inline constexpr std::uint16_t CHANNEL_DEADBAND = 10U;

     enum class CH_SW_Status_c
    {
        DOWN,
        MIDDLE,
         UP,
    };

     inline CH_SW_Status_c CH7_SWA_e{};
     inline CH_SW_Status_c CH8_SWB_e{};
     inline CH_SW_Status_c CH9_SWC_e{};
     inline CH_SW_Status_c CH10_SWD_e{};
    //     enum class CH7_SWA_e : std::uint8_t
    // {
    //     DOWN = 1U,
    //     UP = 2U,
    // };
    //
    // enum class CH8_SWB_e : std::uint8_t
    // {
    //     DOWN = 1U,
    //     UP = 2U,
    // };
    //
    // enum class CH9_SWC_e : std::uint8_t
    // {
    //     DOWN = 1U,
    //     MIDDLE = 2U,
    //     UP = 3U,
    // };
    //
    // enum class CH10_SWD_e : std::uint8_t
    // {
    //     DOWN = 1U,
    //     UP = 2U,
    // };

    /** @brief 标准化后的遥控状态；摇杆通道顺序为右X、右Y、左X、左Y。 */
    struct RC_Data_s
    {
        std::uint16_t channels[CHANNEL_COUNT]{};
        CH_SW_Status_c CH7_SWA_e{};
        CH_SW_Status_c CH8_SWB_e{};
        CH_SW_Status_c CH9_SWC_e{};
        CH_SW_Status_c CH10_SWD_e{};
        bool received{};
        std::uint32_t last_update_tick{};
    };

    /** @brief 在任务上下文读取一份完整遥控快照。 */
    RC_Data_s Snapshot();

    /** @brief 把一个 SBUS 摇杆原始值映射到 [-1, 1]，并应用中心死区。 */
    float Normalize(std::uint16_t raw);

    float RightHorizontal();
    float RightVertical();
    float LeftHorizontal();
    float LeftVertical();

    /** @brief 只在最近收到合法且非 failsafe 的帧时返回 true。 */
    bool IsOnline();

    /** @brief 注册 UART 接收回调；须在调度器运行前调用。 */
    void Init();
} // namespace rc
