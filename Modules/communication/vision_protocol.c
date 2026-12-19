/**
 * @file vision_protocol.c
 * @brief 视觉上位机通信协议实现（步兵通讯协议 V4.0.0）。
 */

#include "vision_protocol.h"

#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(Rx_Gimbal_Data_s) == 17U, "0x10 gimbal data must be 17 bytes");
_Static_assert(sizeof(Rx_Enemy_Data_s) == 1U, "0x11 enemy data must be 1 byte");
_Static_assert(sizeof(Tx_Real_Time_Data_s) == 24U, "0x60 realtime data must be 24 bytes");
_Static_assert(sizeof(Tx_Real_Time_Data_s) + 3U == VISION_REALTIME_FRAME_LEN, "0x60 frame length mismatch");
_Static_assert(sizeof(Tx_NonReal_Time_Data_s) == 5U, "0x61 non-realtime data must be 5 bytes");

/** @brief 和校验：所有字节累加取低 8 位。 */
static uint8_t sum_check(const uint8_t *buf, uint16_t len)
{
    uint8_t sum = 0U;
    for (uint16_t i = 0U; i < len; ++i)
    {
        sum = (uint8_t)(sum + buf[i]);
    }
    return sum;
}

uint16_t vision_parse(const uint8_t *rx_buf, Vision_Recv_s *rx_data, uint16_t rx_buf_len)
{
    if (rx_buf == NULL || rx_data == NULL || rx_buf_len < 3U || rx_buf[0] != VISION_SOF)
    {
        return 0U;
    }

    uint16_t parsed = 0U;
    const uint8_t command = rx_buf[1];

    if (command == (uint8_t)RECEIVE_GIMBAL_CONTROL)
    {
        const uint16_t frame_len = VISION_GIMBAL_FRAME_LEN;
        const uint16_t data_len  = (uint16_t)(2U + sizeof(Rx_Gimbal_Data_s));
        if (rx_buf_len < frame_len)
        {
            return 0U;
        }
        if (rx_buf[data_len] != sum_check(rx_buf, data_len))
        {
            return 0U;
        }

        rx_data->cmd_data_type = RECEIVE_GIMBAL_CONTROL;
        memcpy(&rx_data->gimbal_data, rx_buf + 2U, sizeof(rx_data->gimbal_data));
        // 线上为弧度，内部统一转为角度，与云台控制接口一致。
        rx_data->gimbal_data.yaw *= 180.0f / 3.1415926f;
        rx_data->gimbal_data.pitch *= 180.0f / 3.1415926f;

        parsed = 1U;
        if (rx_buf_len > frame_len)
        {
            parsed += vision_parse(rx_buf + frame_len, rx_data, (uint16_t)(rx_buf_len - frame_len));
        }
    }
    else if (command == (uint8_t)RECEIVE_ENEMY_DATA)
    {
        const uint16_t frame_len = VISION_ENEMY_FRAME_LEN;
        const uint16_t data_len  = (uint16_t)(2U + sizeof(Rx_Enemy_Data_s));
        if (rx_buf_len < frame_len)
        {
            return 0U;
        }
        if (rx_buf[data_len] != sum_check(rx_buf, data_len))
        {
            return 0U;
        }

        rx_data->cmd_data_type = RECEIVE_ENEMY_DATA;
        memcpy(&rx_data->fire_control_data, rx_buf + 2U, sizeof(rx_data->fire_control_data));

        parsed = 1U;
        if (rx_buf_len > frame_len)
        {
            parsed += vision_parse(rx_buf + frame_len, rx_data, (uint16_t)(rx_buf_len - frame_len));
        }
    }

    return parsed;
}

uint16_t vision_build(const Vision_Send_s *tx_data, uint8_t *tx_buf, uint16_t tx_buf_capacity)
{
    if (tx_data == NULL || tx_buf == NULL)
    {
        return 0U;
    }

    uint16_t frame_len = 0U;
    if (tx_data->cmd_data_type == TX_REAL_TIME_DATA)
    {
        frame_len = VISION_REALTIME_FRAME_LEN;
        if (tx_buf_capacity < frame_len)
        {
            return 0U;
        }
        tx_buf[0] = VISION_SOF;
        tx_buf[1] = (uint8_t)TX_REAL_TIME_DATA;
        memcpy(tx_buf + 2U, &tx_data->real_time_data, sizeof(tx_data->real_time_data));
    }
    else if (tx_data->cmd_data_type == TX_NONREAL_TIME_DATA)
    {
        frame_len = VISION_NONREALTIME_FRAME_LEN;
        if (tx_buf_capacity < frame_len)
        {
            return 0U;
        }
        tx_buf[0] = VISION_SOF;
        tx_buf[1] = (uint8_t)TX_NONREAL_TIME_DATA;
        memcpy(tx_buf + 2U, &tx_data->non_real_time_data, sizeof(tx_data->non_real_time_data));
    }
    else
    {
        return 0U;
    }

    tx_buf[frame_len - 1U] = sum_check(tx_buf, (uint16_t)(frame_len - 1U));
    return frame_len;
}
