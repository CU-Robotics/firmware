#pragma once
#include "math.h"
#include <Arduino.h>
#include "lowpass_filter.hpp"

/// @brief Number of raw derivatives averaged by FilteredDerivative
constexpr int DERIVATIVE_SAMPLES = 3;

/// @brief Differentiates a signal and low-passes the result
class FilteredDerivative {
private:
    /// @brief low-pass on the raw derivative
    LowpassFilter<DERIVATIVE_SAMPLES> lowpass;
    /// @brief previous input
    float prev = 0;
    /// @brief whether prev holds a sample yet
    bool primed = false;

public:
    /// @brief differentiate one sample. The first sample after construction or reset gives 0.
    /// @param x input sample
    /// @param dt time since the last sample in seconds
    /// @param wrap whether x is an angle that wraps at 2*pi
    /// @return filtered derivative
    float filter(float x, float dt, bool wrap) {
        float delta = primed ? x - prev : 0;
        if (wrap) delta = remainderf(delta, 2 * (float)PI);
        prev = x;
        primed = true;
        return lowpass.filter(delta / dt);
    }

    /// @brief forget all past samples
    void reset() {
        lowpass.reset();
        primed = false;
    }
};
