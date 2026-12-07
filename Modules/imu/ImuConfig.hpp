/** @file ImuConfig.hpp @brief 通用的三维旋转矩阵校验和向量变换。 */
#pragma once
#include <array>

namespace imu
{
    using Rotation = std::array<std::array<float, 3>, 3>;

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

    inline std::array<float, 3> Rotate(const Rotation& rotation, const std::array<float, 3>& vector)
    {
        std::array<float, 3> result{};
        for (unsigned i = 0; i < 3; ++i)
            for (unsigned j = 0; j < 3; ++j) result[i] += rotation[i][j] * vector[j];
        return result;
    }
}
