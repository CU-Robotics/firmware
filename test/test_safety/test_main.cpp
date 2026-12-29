#include <Arduino.h>
#include <unity.h>

#include <cstring>

#include "utils/safety_state.hpp"

namespace {

// Return a fresh SafetyState that is armed: no faults, with gimbal power on for exactly the settle time.
SafetyState make_armed_safety_state() {
    host_fake_micros = 0;
    SafetyState s;
    s.evaluate(Reason::NONE, false, true, false, true);
    host_fake_micros = GIMBAL_POWER_SETTLE_US;
    s.evaluate(Reason::NONE, false, true, false, true);
    return s;
}

} // namespace

// Individual inputs

void test_no_faults_arms_motors() {
    SafetyState s = make_armed_safety_state();
    TEST_ASSERT_EQUAL_HEX16(Reason::NONE, s.evaluate(Reason::NONE, false, true, false, true));
    TEST_ASSERT_EQUAL_HEX16(Reason::NONE, s.active_reasons());
    TEST_ASSERT_TRUE(s.motors_armed());
    TEST_ASSERT_FALSE(s.is_safety_mode_active());
}

void test_input_transmitter() {
    SafetyState s = make_armed_safety_state();
    TEST_ASSERT_EQUAL_HEX16(Reason::TRANSMITTER, s.evaluate(Reason::NONE, true, true, false, true));
    TEST_ASSERT_EQUAL_HEX16(Reason::TRANSMITTER, s.active_reasons());
    TEST_ASSERT_FALSE(s.motors_armed());
    TEST_ASSERT_TRUE(s.is_safety_mode_active());
}

void test_input_not_configured() {
    SafetyState s = make_armed_safety_state();
    TEST_ASSERT_EQUAL_HEX16(Reason::NOT_CONFIGURED, s.evaluate(Reason::NONE, false, false, false, true));
    TEST_ASSERT_FALSE(s.motors_armed());
}

void test_input_slow_loop() {
    SafetyState s = make_armed_safety_state();
    TEST_ASSERT_EQUAL_HEX16(Reason::SLOW_LOOP, s.evaluate(Reason::NONE, false, true, true, true));
    TEST_ASSERT_FALSE(s.motors_armed());
}

void test_input_gimbal_power_off() {
    SafetyState s = make_armed_safety_state();
    TEST_ASSERT_EQUAL_HEX16(Reason::GIMBAL_POWER_OFF, s.evaluate(Reason::NONE, false, true, false, false));
    TEST_ASSERT_FALSE(s.motors_armed());
}

void test_input_pre_flight_flags() {
    SafetyState s = make_armed_safety_state();
    // FAST_MODE is above bit 7, so this also catches the mask being narrowed to 8 bits
    const uint16_t flags = Reason::WHEEL_NOT_ZERO | Reason::FLYWHEEL_ON | Reason::FEEDER_ON | Reason::FAST_MODE;
    TEST_ASSERT_EQUAL_HEX16(flags, s.evaluate(flags, false, true, false, true));
    TEST_ASSERT_EQUAL_HEX16(flags, s.active_reasons());
    TEST_ASSERT_FALSE(s.motors_armed());
}

void test_all_bad_at_once() {
    host_fake_micros = 0;
    SafetyState s;
    const uint16_t expected =
        Reason::TRANSMITTER | Reason::NOT_CONFIGURED | Reason::SLOW_LOOP | Reason::GIMBAL_POWER_OFF | Reason::FEEDER_ON;
    TEST_ASSERT_EQUAL_HEX16(expected, s.evaluate(Reason::FEEDER_ON, true, false, true, false));
}

void test_fault_clears_when_input_recovers() {
    SafetyState s = make_armed_safety_state();
    s.evaluate(Reason::FEEDER_ON, true, false, true, true);
    TEST_ASSERT_EQUAL_HEX16(Reason::NONE, s.evaluate(Reason::NONE, false, true, false, true));
    TEST_ASSERT_TRUE(s.motors_armed());
}

// Gimbal power settling

void test_gimbal_power_settling_until_settle_time() {
    host_fake_micros = 0;
    SafetyState s;
    TEST_ASSERT_EQUAL_HEX16(Reason::GIMBAL_POWER_SETTLING, s.evaluate(Reason::NONE, false, true, false, true));
    host_fake_micros = GIMBAL_POWER_SETTLE_US - 1;
    TEST_ASSERT_EQUAL_HEX16(Reason::GIMBAL_POWER_SETTLING, s.evaluate(Reason::NONE, false, true, false, true));
    host_fake_micros = GIMBAL_POWER_SETTLE_US;
    TEST_ASSERT_EQUAL_HEX16(Reason::NONE, s.evaluate(Reason::NONE, false, true, false, true));
}

void test_gimbal_power_cycle_restarts_settling() {
    SafetyState s = make_armed_safety_state();

    host_fake_micros += 1000;
    s.evaluate(Reason::NONE, false, true, false, false);
    host_fake_micros += 1000;
    TEST_ASSERT_EQUAL_HEX16(Reason::GIMBAL_POWER_SETTLING, s.evaluate(Reason::NONE, false, true, false, true));
    TEST_ASSERT_FALSE(s.motors_armed());

    host_fake_micros += GIMBAL_POWER_SETTLE_US;
    TEST_ASSERT_EQUAL_HEX16(Reason::NONE, s.evaluate(Reason::NONE, false, true, false, true));
}

// Reason names

void test_reasons_to_string_none() {
    char buf[SafetyState::REASON_STR_LEN];
    SafetyState::reasons_to_string(Reason::NONE, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("none", buf);
}

void test_reasons_to_string_multiple() {
    char buf[SafetyState::REASON_STR_LEN];
    SafetyState::reasons_to_string(Reason::TRANSMITTER | Reason::SLOW_LOOP, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("transmitter slow-loop", buf);
}

void test_reasons_to_string_all_fit_in_default_buffer() {
    char buf[SafetyState::REASON_STR_LEN];
    char oversized[2 * SafetyState::REASON_STR_LEN];
    SafetyState::reasons_to_string(UINT16_MAX, buf, sizeof(buf));
    SafetyState::reasons_to_string(UINT16_MAX, oversized, sizeof(oversized));
    TEST_ASSERT_EQUAL_STRING(oversized, buf);
}

void test_reasons_to_string_truncates_to_small_buffer() {
    char buf[8];
    memset(buf, 'A', sizeof(buf));
    SafetyState::reasons_to_string(Reason::TRANSMITTER | Reason::SLOW_LOOP, buf, 5);
    TEST_ASSERT_EQUAL_STRING("tran", buf);
    // Bytes past the given length must be untouched
    TEST_ASSERT_EQUAL_CHAR('A', buf[5]);
}

void setup() {
    UNITY_BEGIN();

    RUN_TEST(test_no_faults_arms_motors);
    RUN_TEST(test_input_transmitter);
    RUN_TEST(test_input_not_configured);
    RUN_TEST(test_input_slow_loop);
    RUN_TEST(test_input_gimbal_power_off);
    RUN_TEST(test_input_pre_flight_flags);
    RUN_TEST(test_all_bad_at_once);
    RUN_TEST(test_fault_clears_when_input_recovers);

    RUN_TEST(test_gimbal_power_settling_until_settle_time);
    RUN_TEST(test_gimbal_power_cycle_restarts_settling);

    RUN_TEST(test_reasons_to_string_none);
    RUN_TEST(test_reasons_to_string_multiple);
    RUN_TEST(test_reasons_to_string_all_fit_in_default_buffer);
    RUN_TEST(test_reasons_to_string_truncates_to_small_buffer);

    UNITY_END();
}

void loop() {}
