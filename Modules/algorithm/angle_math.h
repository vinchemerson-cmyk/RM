/**
 * @file angle_math.h
 * @brief 右手坐标系的角度与采样时效换算；无硬件依赖。
 */
//                                                                              ████
//        ██████████████████████████████                                        ██████
//        ██████████████████████████████                        ████████████████████████████████████
//                                ██████                        ████████████████████████████████████
//                                ██████                        ██████                        ██████
//        ██████                  ██████                        ██████          ████          ██████
//        ██████                  ██████                                        ████
//        ████████                ██████                          ████████████████████████████████
//        ██████████████████████████████                          ████████████████████████████████
//        ██████████████████████████████                          ██████        ████        ██████
//        ██████                  ██████                          ██████        ████        ██████
//        ██████                                                  ████████████████████████████████
//        ██████                                                  ████████████████████████████████
//        ██████                        ████                      ██████        ████        ██████
//          ████                      ██████                      ████████████████████████████████
//          ██████                    ██████                      ████████████████████████████████
//          ████████████████████████████████                      ██████        ████        ██████
//            ████████████████████████████                                      ████
//                  ████████████████                                            ████
//                                                                              ████
#pragma once
#include <cmath>
#include <cstdint>

namespace angleMath
{
    inline constexpr float kDegToRad = 0.017453292519943295F;
    inline constexpr float kRadToDeg = 57.29577951308232F;

    inline float Wrap180(float degrees) { return std::remainder(degrees, 360.0F); }

    inline bool Fresh(uint32_t now, uint32_t sample, uint32_t timeoutMs, uint32_t frequency)
    {
        return frequency != 0U && static_cast<uint64_t>(now - sample) * 1000U <
               static_cast<uint64_t>(timeoutMs) * frequency;
    }

    // 向上取整，避免把尚不足 1 ms 的年龄当成零；饱和而不回绕。
    inline uint16_t AgeMs(uint32_t now, uint32_t sample, uint32_t frequency)
    {
        if (frequency == 0U) return UINT16_MAX;
        const uint64_t age = (static_cast<uint64_t>(now - sample) * 1000U + frequency - 1U) / frequency;
        return age < UINT16_MAX ? static_cast<uint16_t>(age) : UINT16_MAX;
    }
}
