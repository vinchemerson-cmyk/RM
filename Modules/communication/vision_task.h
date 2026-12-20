/**
 * @file vision_task.h
 * @brief 视觉上位机 USB CDC 通信任务与数据访问入口。
 */

#ifndef INFANTRY_H723_VISION_TASK_H
#define INFANTRY_H723_VISION_TASK_H

#include "communication/vision_protocol.h"

namespace vision
{
    /** @brief 注册 USB 接收回调并创建视觉通信任务；重复调用不重复创建。 */
    void Init();

    /** @brief 最近 50 ms 内解析到过合法帧时返回 true。 */
    bool Online();

    /** @brief 获取一份视觉接收数据快照（关中断拷贝）。 */
    Vision_Recv_s RecvSnapshot();

    /** @brief 供云台控制使用的视觉目标状态快照（角度与角速度均统一为度 / 度每秒）。 */
    struct AimState
    {
        bool     gimbal_fresh{};
        bool     enemy_fresh{};
        bool     track_active{};    ///< 0x10 新鲜且（未收到 0x11 或 find_target == 1）
        uint32_t gimbal_seq{};      ///< 每次解析到合法 0x10 递增
        uint32_t gimbal_tick{};
        float    yaw_deg{};         ///< 世界系目标 yaw（度）
        float    pitch_deg{};       ///< 世界系目标 pitch（度）
        float    yaw_speed_dps{};   ///< 目标 yaw 角速度前馈（°/s）
        float    pitch_speed_dps{}; ///< 目标 pitch 角速度前馈（°/s）
        bool     fire_flag{};
        uint8_t  loader_frequency{};
        bool     find_target{};
        uint8_t  distance_m{};
    };

    /** @brief 获取经有效性/时效性校验后的视觉自瞄目标快照。 */
    AimState LatestAimState();

    struct WorldMotion
    {
        float vx_mps{}, vy_mps{};
        float ax_mps2{}, ay_mps2{};
    };

    /** @brief 更新 0x60 世界系平移量，未提供或超过 50 ms 时填零。 */
    void SetWorldMotion(const WorldMotion& motion);

    /** @brief 更新 0x61 非实时数据；未设置时默认蓝方、常规自瞄、不追踪。 */
    void SetNonRealtimeData(const Tx_NonReal_Time_Data_s& data);
} // namespace vision

#endif // INFANTRY_H723_VISION_TASK_H
