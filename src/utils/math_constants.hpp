#pragma once

#include <numbers>

// float versions of Arduino's PI, HALF_PI, TWO_PI and M_PI. Those are double
// literals, so any float math that uses them silently runs in double precision.
inline constexpr float PI_F = std::numbers::pi_v<float>;
inline constexpr float HALF_PI_F = PI_F / 2.0f;
inline constexpr float TWO_PI_F = PI_F * 2.0f;
inline constexpr float RAD_TO_DEG_F = 180.0f / PI_F;
inline constexpr float DEG_TO_RAD_F = PI_F / 180.0f;
