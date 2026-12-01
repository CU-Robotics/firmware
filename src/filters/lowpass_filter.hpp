#pragma once

/// @brief Moving average low-pass. Delays the signal by (N - 1) / 2 samples.
/// @tparam N number of samples to average
template <int N> class LowpassFilter {
private:
    /// @brief last N samples, starting from zero
    float samples[N] = {};
    /// @brief index of the oldest sample
    int oldest = 0;

public:
    /// @brief filter one sample
    /// @param x input sample
    /// @return mean of the last N samples
    float filter(float x) {
        samples[oldest] = x;
        oldest = (oldest + 1) % N;
        // summed fresh each time so a non-finite sample or rounding error can't stay in a running total
        float sum = 0;
        for (float sample : samples) sum += sample;
        return sum / N;
    }

    /// @brief clear all samples
    void reset() { *this = LowpassFilter(); }
};
