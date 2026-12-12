#include <Arduino.h>
#include <unity.h>
#include <math.h>

#include "filters/pid_filter.hpp"
#include "filters/lowpass_filter.hpp"

// Low Pass tests

void test_lowpass_passthrough() {
    LowpassFilter lpf(0.0f);

    float output = lpf.filter(5.0f);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.0f, output);
}

void test_lowpass_smoothing() {
    LowpassFilter lpf(0.5f);

    lpf.filter(1.0f);
    float output = lpf.filter(1.0f);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.75f, output);
}

void test_lowpass_convergence() {
    LowpassFilter lpf(0.4f);

    float output = 0.0f;
    for (int i = 0; i < 50; i++) {
        output = lpf.filter(10.0f);
    }

    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 10.0f, output);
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

    pid.setpoint = 0.0f;

    pid.measurement = 4.0f;
    pid.filter(1.0f, false, false);

    pid.measurement = 3.0f;
    float output = pid.filter(1.0f, false, false);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, output);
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

void test_integral_accumulates_until_disabled() {
    PIDFilter pid;
    pid.ki = 0.5f;
    pid.setpoint = 1.0f;

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.125f, pid.filter(0.25f, false, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, pid.filter(0.75f, false, false));
    pid.ki = 0.0f;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.filter(0.25f, false, false));
    pid.ki = 0.5f;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.125f, pid.filter(0.25f, false, false));
}

void test_integral_respects_output_limits() {
    PIDFilter pid;
    pid.ki = 1.0f;
    pid.setpoint = 1.0f;

    pid.kf = 1.0f;
    TEST_ASSERT_EQUAL_FLOAT(1.0f, pid.filter(1.0f, true, false));
    pid.kf = 0.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.125f, pid.filter(0.125f, true, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, pid.filter(1.0f, true, false));

    pid.setpoint = -1.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.125f, pid.filter(0.125f, true, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.25f, pid.filter(1.0f, true, false));
}

void test_integral_limit_does_not_clamp_unbounded_output() {
    PIDFilter pid;
    pid.ki = 1.0f;
    pid.setpoint = 1.0f;
    pid.kf = 3.0f;
    constexpr float limit = 0.25f;

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.25f, pid.filter(10.0f, false, false, limit));
    pid.setpoint = -1.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.125f, pid.filter(0.125f, false, false, limit));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.75f, pid.filter(10.0f, false, false, limit));
}

void test_invalid_dt_preserves_integral_and_skips_derivative() {
    PIDFilter pid;
    pid.ki = 1.0f;
    pid.setpoint = 1.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, pid.filter(0.25f, false, false));

    pid.kd = 1.0f;
    pid.setpoint = 2.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, pid.filter(0.0f, false, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, pid.filter(-1.0f, false, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, pid.filter(INFINITY, false, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, pid.filter(NAN, false, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.75f, pid.filter(0.25f, false, false));
}

void setup() {
    delay(2000);

    UNITY_BEGIN();

    // PIDF tests
    RUN_TEST(test_wrap_around);
    RUN_TEST(test_proportional);
    RUN_TEST(test_derivative);
    RUN_TEST(test_output_bound);
    RUN_TEST(test_feedforward);
    RUN_TEST(test_integral_accumulates_until_disabled);
    RUN_TEST(test_integral_respects_output_limits);
    RUN_TEST(test_integral_limit_does_not_clamp_unbounded_output);
    RUN_TEST(test_invalid_dt_preserves_integral_and_skips_derivative);

    // Low Pass tests
    RUN_TEST(test_lowpass_passthrough);
    RUN_TEST(test_lowpass_smoothing);
    RUN_TEST(test_lowpass_convergence);

    UNITY_END();
}

void loop() {}