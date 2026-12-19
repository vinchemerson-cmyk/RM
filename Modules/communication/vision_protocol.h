/**
 * @file vision_protocol.h
 * @brief 视觉上位机通信协议（步兵通讯协议 V4.0.0，USB CDC 虚拟串口）。
 *
 * 帧格式: 0x55 | TYPE | data... | SUMCRC
 * SUMCRC = 前面所有字节累加取低 8 位。
 * 位域按 LSB 编号: data0(0) 为最低位。
 */

#ifndef INFANTRY_H723_VISION_PROTOCOL_H
#define INFANTRY_H723_VISION_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define VISION_SOF                   0x55U
#define VISION_GIMBAL_FRAME_LEN      20U
#define VISION_ENEMY_FRAME_LEN       4U
#define VISION_REALTIME_FRAME_LEN    27U
#define VISION_NONREALTIME_FRAME_LEN 8U

    typedef enum
    {
        RECEIVE_GIMBAL_CONTROL = 0x10,
        RECEIVE_ENEMY_DATA     = 0x11,
    } Rx_Data_type_e;

    typedef enum
    {
        TX_REAL_TIME_DATA    = 0x60,
        TX_NONREAL_TIME_DATA = 0x61,
    } Tx_Data_type_e;

    typedef enum
    {
        AIM_NORMAL             = 0,
        AIM_OUTPOST            = 1,
        AIM_SMALL_ENERGY_BUFF  = 2,
    } Aimbot_Mode_e;

    typedef enum
    {
        COLOR_BLUE = 0,
        COLOR_RED  = 1,
    } Self_Color_e;

#pragma pack(1)
    /** @brief 0x10 云台控制帧数据段（17 字节）。 */
    typedef struct
    {
        uint8_t fire_flag : 1;        // data0(0) 1:开火 0:停火
        uint8_t loader_frequency : 5; // data0(1:5) 连发弹频 0~30Hz
        uint8_t reserved_0 : 2;       // data0(6:7) 保留
        float   yaw;                  // 云台相对 world 的 yaw，弧度
        float   pitch;                // 云台相对 world 的 pitch，弧度
        float   yaw_speed;            // yaw 轴角速度前馈，rad/s
        float   pitch_speed;          // pitch 轴角速度前馈，rad/s
    } Rx_Gimbal_Data_s;

    /** @brief 0x11 敌方单位信息数据段（1 字节）。 */
    typedef struct
    {
        uint8_t find_target : 1; // data0(0) 1:发现目标 0:未发现
        uint8_t distance : 7;    // data0(1:7) 距离，单位 m
    } Rx_Enemy_Data_s;
#pragma pack()

    /** @brief 视觉接收数据集合。yaw/pitch 解析后为角度制。 */
    typedef struct
    {
        Rx_Data_type_e  cmd_data_type;
        Rx_Gimbal_Data_s gimbal_data;
        Rx_Enemy_Data_s  fire_control_data;
    } Vision_Recv_s;

#pragma pack(1)
    /** @brief 0x60 实时性数据（24 字节）。 */
    typedef struct
    {
        float yaw;        // CloudYaw，弧度
        float pitch;      // CloudPitch，弧度
        float Velocity_X; // 世界系 x 轴速度，m/s
        float Velocity_Y; // 世界系 y 轴速度，m/s
        float Acceleration_X; // data16..19，世界系 x 轴加速度，m/s²
        float Acceleration_Y; // data20..23，世界系 y 轴加速度，m/s²
    } Tx_Real_Time_Data_s;

    /** @brief 0x61 非实时性数据（5 字节）。 */
    typedef struct
    {
        uint8_t aimbot_mode : 2;     // data0(0:1) 0:常规 1:前哨站 2:小能量机关
        uint8_t self_team_color : 1; // data0(2) 0:蓝 1:红
        uint8_t is_track : 1;        // data0(3) 1:追踪
        uint8_t shoot_heat_rate : 4; // data0(4:7) 枪口热量十分比 0~10
        float   referee_bull_speed;  // 裁判系统弹速，m/s
    } Tx_NonReal_Time_Data_s;
#pragma pack()

    /** @brief 视觉发送数据集合。 */
    typedef struct
    {
        Tx_Data_type_e         cmd_data_type;
        Tx_Real_Time_Data_s    real_time_data;
        Tx_NonReal_Time_Data_s non_real_time_data;
    } Vision_Send_s;

    /**
     * @brief 解析一包 USB 接收数据（可包含多帧）。
     * @return 成功解析的帧数（0 表示无合法帧）。
     */
    uint16_t vision_parse(const uint8_t *rx_buf, Vision_Recv_s *rx_data, uint16_t rx_buf_len);

    /**
     * @brief 组一帧发送数据。
     * @return 帧总长度（含帧头与校验），0 表示失败。
     */
    uint16_t vision_build(const Vision_Send_s *tx_data, uint8_t *tx_buf, uint16_t tx_buf_capacity);

#ifdef __cplusplus
}
#endif

#endif /* INFANTRY_H723_VISION_PROTOCOL_H */
