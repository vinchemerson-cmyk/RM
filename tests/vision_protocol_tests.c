#include "communication/vision_protocol.h"
#include <string.h>

#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)

int main(void)
{
    const uint8_t expected[] = {
        0x55, 0x60, 0, 0, 0x80, 0x3f, 0, 0, 0, 0xc0,
        0, 0, 0x40, 0x40, 0, 0, 0x80, 0xc0,
        0, 0, 0xa0, 0x40, 0, 0, 0xc0, 0xc0, 0x54
    };
    Vision_Send_s tx = {.cmd_data_type = TX_REAL_TIME_DATA,
                        .real_time_data = {.yaw = 1, .pitch = -2, .Velocity_X = 3, .Velocity_Y = -4,
                                           .Acceleration_X = 5, .Acceleration_Y = -6}};
    uint8_t buf[27] = {0};
    CHECK(vision_build(&tx, buf, 19) == 0);
    CHECK(vision_build(&tx, buf, 26) == 0);
    CHECK(vision_build(&tx, buf, sizeof buf) == sizeof expected);
    CHECK(memcmp(buf, expected, sizeof expected) == 0);
    tx.cmd_data_type = TX_NONREAL_TIME_DATA;
    tx.non_real_time_data.shoot_heat_rate = 10;
    tx.non_real_time_data.referee_bull_speed = 1;
    const uint8_t status[] = {0x55, 0x61, 0xa0, 0, 0, 0x80, 0x3f, 0x15};
    CHECK(vision_build(&tx, buf, sizeof buf) == sizeof status);
    CHECK(memcmp(buf, status, sizeof status) == 0);

    Vision_Recv_s rx = {0};
    uint8_t frames[24] = {0x55, 0x10, [19] = 0x65, 0x55, 0x11, 0x0b, 0x71};
    CHECK(vision_parse(frames, &rx, 19) == 0);
    CHECK(vision_parse(frames, &rx, sizeof frames) == 2);
    CHECK(rx.fire_control_data.find_target && rx.fire_control_data.distance == 5);
    frames[19] ^= 1;
    CHECK(vision_parse(frames, &rx, sizeof frames) == 0);
    return 0;
}
