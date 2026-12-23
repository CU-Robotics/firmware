#include "pitch_linkage.hpp"

#include <algorithm>
#include <cmath>

namespace pitch_linkage {
namespace {
// All in mm, from the CAD
/// From the crank's shaft to the arm's pivot, horizontally and up
constexpr float PIVOT_X = 140.0f;
constexpr float PIVOT_Y = 72.0f;
/// From the arm's pivot to the coupler's pin on the arm
constexpr float ARM = 271.75f;
constexpr float COUPLER = 201.5f;
constexpr float CRANK = 54.0f;
/// Direction from the arm's pivot to that pin with the arm level (rad)
constexpr float LEVEL = 3.1612809f;
constexpr float TWO_PI = 6.2831853f;
/// Smallest sine of the angle between crank and pin that the ratio is worked out with. It is 0 at a dead center,
/// and 0.07 with the arm level
constexpr float MIN_SINE = 0.03f;

/// @brief Where the coupler's pin on the arm is from the crank's shaft, and what the crank angle follows from.
struct Pin {
    float x;
    float y;
    float distance;
    /// Cosine of the angle at the shaft between the crank and the pin, past +-1 where the linkage can't close
    float cosine;
};

Pin pin_at(float joint) {
    const float angle = LEVEL + joint;
    const float x = PIVOT_X + ARM * std::cos(angle);
    const float y = PIVOT_Y + ARM * std::sin(angle);
    const float distance = std::hypot(x, y);
    return { x, y, distance, (CRANK * CRANK + distance * distance - COUPLER * COUPLER) / (2 * CRANK * distance) };
}
} // namespace

float crank_from_joint(float joint) {
    const Pin pin = pin_at(joint);
    // The pin stays above the shaft, so neither angle wraps
    return std::atan2(pin.y, pin.x) + std::acos(std::clamp(pin.cosine, -1.0f, 1.0f)) - TWO_PI;
}

float joint_from_crank(float crank) {
    const float x = CRANK * std::cos(crank) - PIVOT_X;
    const float y = CRANK * std::sin(crank) - PIVOT_Y;
    const float distance = std::hypot(x, y);
    const float cosine = (ARM * ARM + distance * distance - COUPLER * COUPLER) / (2 * ARM * distance);
    return std::remainder(std::atan2(y, x) - std::acos(cosine) - LEVEL, TWO_PI);
}

float crank_ratio(float joint) {
    const Pin pin = pin_at(joint);
    // How the pin moves per radian of the joint, along its direction from the shaft and around it
    const float dx = PIVOT_Y - pin.y;
    const float dy = pin.x - PIVOT_X;
    const float outward = (pin.x * dx + pin.y * dy) / pin.distance;
    const float around = (pin.x * dy - pin.y * dx) / (pin.distance * pin.distance);

    const float cosine_rate = outward * (1 / CRANK - pin.cosine / pin.distance);
    const float sine = std::sqrt(std::max(1 - pin.cosine * pin.cosine, MIN_SINE * MIN_SINE));
    return around - cosine_rate / sine;
}
} // namespace pitch_linkage
