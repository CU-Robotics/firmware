#include <Arduino.h>
#include <unity.h>
#include <math.h>

#include "filters/pid_filter.hpp"
#include "filters/lowpass_filter.hpp"
#include "filters/filtered_derivative.hpp"

// Low Pass tests

/// @brief loop period in seconds
constexpr float DT = 1e-3f;

void test_lowpass_average() {
    LowpassFilter<3> lpf;

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, lpf.filter(3.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.0f, lpf.filter(6.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 6.0f, lpf.filter(9.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 9.0f, lpf.filter(12.0f)); // the first sample has dropped out
}

void test_lowpass_reset() {
    LowpassFilter<3> lpf;

    lpf.filter(5.0f);
    lpf.reset();

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, lpf.filter(3.0f));
}

// Filtered derivative tests

void test_filtered_derivative_wrap() {
    FilteredDerivative derivative;

    // constant 3 rad/s across the +-PI boundary
    float output = 0.0f;
    float angle = 3.0f;
    for (int i = 0; i < 200; i++) {
        output = derivative.filter(angle, DT, true);
        angle += 3.0f * DT;
        if (angle > (float)PI) angle -= 2.0f * (float)PI;
    }

    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 3.0f, output);
}

void test_filtered_derivative_reset() {
    FilteredDerivative derivative;

    derivative.filter(0.0f, DT, false);
    derivative.filter(1.0f, DT, false);
    derivative.reset();

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, derivative.filter(7.0f, DT, false));
}

// PID tests

void test_wrap_around() {
    PIDFilter pid;

    pid.set_gains(1.0f, 0.0f, 0.0f, 0.0f);

    pid.setpoint = 0.1f;
    pid.measurement = 2.0f * PI - 0.1f;

    float output = pid.filter(1.0f, false, true);

    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 0.2f, output);
}

void test_proportional() {
    PIDFilter pid;

    pid.set_gains(2.0f, 0.0f, 0.0f, 0.0f);

    pid.setpoint = 3.0f;
    pid.measurement = 1.0f;

    float output = pid.filter(1.0f, false, false);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f, output);
}

void test_derivative() {
    PIDFilter pid;

    pid.set_gains(0.0f, 0.0f, 1.0f, 0.0f);

    // error ramps at 2 per second, so the D-term should settle to 2
    float output = 0.0f;
    for (int i = 0; i < 200; i++) {
        pid.setpoint = 2.0f * i * DT;
        output = pid.filter(DT, false, false);
    }

    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 2.0f, output);
}

void test_derivative_no_kick() {
    PIDFilter pid;

    pid.set_gains(0.0f, 0.0f, 1.0f, 0.0f);
    pid.setpoint = 5.0f;

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, pid.filter(DT, false, false));
}

void test_derivative_recovers_from_nan() {
    PIDFilter pid;

    pid.set_gains(1.0f, 0.0f, 1.0f, 0.0f);

    pid.measurement = NAN;
    pid.filter(DT, false, false);
    pid.measurement = 0.0f;
    // the NaN error, then the difference from it, stay in the average for DERIVATIVE_SAMPLES more ticks
    for (int i = 0; i < DERIVATIVE_SAMPLES; i++) pid.filter(DT, false, false);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, pid.filter(DT, false, false));
}

void test_output_bound() {
    PIDFilter pid;

    pid.set_gains(10.0f, 0.0f, 0.0f, 0.0f);

    pid.setpoint = 1.0f;
    pid.measurement = 0.0f;

    float output = pid.filter(1.0f, true, false);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, output);
}

void test_feedforward() {
    PIDFilter pid;

    pid.set_gains(0.0f, 0.0f, 0.0f, 0.5f);

    pid.setpoint = 0.0f;
    pid.measurement = 0.0f;

    float output = pid.filter(1.0f, false, false);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, output);
}

void setup() {
    delay(2000);

    UNITY_BEGIN();

    // PIDF tests
    RUN_TEST(test_wrap_around);
    RUN_TEST(test_proportional);
    RUN_TEST(test_derivative);
    RUN_TEST(test_derivative_no_kick);
    RUN_TEST(test_derivative_recovers_from_nan);
    RUN_TEST(test_output_bound);
    RUN_TEST(test_feedforward);

    // Low Pass tests
    RUN_TEST(test_lowpass_average);
    RUN_TEST(test_lowpass_reset);

    // Filtered derivative tests
    RUN_TEST(test_filtered_derivative_wrap);
    RUN_TEST(test_filtered_derivative_reset);

    UNITY_END();
}

void loop() {}