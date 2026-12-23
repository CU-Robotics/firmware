#include "linear_linkage.hpp"

#include <algorithm>
#include <cmath>

namespace linear_linkage {
namespace {
// All in m, from the CAD
constexpr float CRANK = 0.270f;
constexpr float COUPLER = 0.303f;
/// From the crank's shaft to the coupler's pin on the slide, retracted: out along the slide, and up
constexpr float PIN_X = 0.0382f;
constexpr float PIN_Y = 0.065f;
/// Smallest sine of the angle between crank and pin that the ratio is worked out with. It is 0 at the dead center, and
/// 0.07 fully out
constexpr float MIN_SINE = 0.03f;

/// @brief Cosine of the angle at the shaft between the crank and the pin, past +-1 where the linkage can't close.
float crank_cosine(float distance) {
    return (CRANK * CRANK + distance * distance - COUPLER * COUPLER) / (2 * CRANK * distance);
}
} // namespace

float crank_from_joint(float joint) {
    const float x = PIN_X + joint;
    const float cosine = crank_cosine(std::hypot(x, PIN_Y));
    return -std::atan2(PIN_Y, x) - std::acos(std::clamp(cosine, -1.0f, 1.0f));
}

float joint_from_crank(float crank) {
    // how far the pin is above the crank's end
    const float above = PIN_Y + CRANK * std::sin(crank);
    return CRANK * std::cos(crank) + std::sqrt(std::max(COUPLER * COUPLER - above * above, 0.0f)) - PIN_X;
}

float crank_ratio(float joint) {
    const float x = PIN_X + joint;
    const float distance = std::hypot(x, PIN_Y);
    const float cosine = crank_cosine(distance);
    const float cosine_rate = x / distance * (1 / CRANK - cosine / distance);
    const float sine = std::sqrt(std::max(1 - cosine * cosine, MIN_SINE * MIN_SINE));
    return PIN_Y / (distance * distance) + cosine_rate / sine;
}
} // namespace linear_linkage
