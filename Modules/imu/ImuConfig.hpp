/** @file ImuConfig.hpp @brief 各板 BMI088 安装方向与传感器坐标中的陀螺零偏。 */
#pragma once
#include <array>

namespace imu
{
    using Rotation = std::array<std::array<float, 3>, 3>;
    // body = R * sensor；机体坐标 x 前、y 左、z 上。云台 body 随枪管 pitch 一起运动。
    // 默认沿用旧代码的轴向。必须按实物填写：这两个矩阵不是已经实测的安装标定。
    inline constexpr Rotation kGimbalSensorToBody{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    inline constexpr Rotation kChassisSensorToBody{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    inline constexpr std::array<float, 3> kGimbalGyroBiasRadS{};
    inline constexpr std::array<float, 3> kChassisGyroBiasRadS{};

    constexpr float Abs(float value) { return value < 0.0F ? -value : value; }//求绝对值
    constexpr bool ValidRotation(const Rotation& rotation)//合法旋转
    {
        for (unsigned i = 0; i < 3; ++i)
            for (unsigned j = 0; j < 3; ++j)
            {
                if (!(rotation[i][j] >= -1.0F && rotation[i][j] <= 1.0F)) return false;
                float dot = 0.0F;
                for (unsigned k = 0; k < 3; ++k) dot += rotation[i][k] * rotation[j][k];
                if (Abs(dot - (i == j ? 1.0F : 0.0F)) > 0.001F) return false;
            }
        const float determinant =
            rotation[0][0] * (rotation[1][1] * rotation[2][2] - rotation[1][2] * rotation[2][1]) -
            rotation[0][1] * (rotation[1][0] * rotation[2][2] - rotation[1][2] * rotation[2][0]) +
            rotation[0][2] * (rotation[1][0] * rotation[2][1] - rotation[1][1] * rotation[2][0]);
        return Abs(determinant - 1.0F) < 0.001F;
    }
    static_assert(ValidRotation(kGimbalSensorToBody) && ValidRotation(kChassisSensorToBody),
                  "IMU mounting matrices must be proper rotations");

    inline std::array<float, 3> Rotate(const Rotation& rotation, const std::array<float, 3>& vector)
    {
        std::array<float, 3> result{};
        for (unsigned i = 0; i < 3; ++i)
            for (unsigned j = 0; j < 3; ++j) result[i] += rotation[i][j] * vector[j];
        return result;
    }
}
