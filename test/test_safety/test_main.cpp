<<<<<<< HEAD
=======
#include <Arduino.h>
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
#include <unity.h>
#include <cstring>
#include "utils/safety_state.hpp"

<<<<<<< HEAD
void test_individual_inputs() {
    host_fake_micros = 0;
    SafetyState s;

    // let gimbal power settle first
    s.evaluate(false, true, false, true);
    host_fake_micros = GIMBAL_POWER_SETTLE_US;
    s.evaluate(false, true, false, true);

    s.evaluate(true, true, false, true);
    TEST_ASSERT_EQUAL(SafetyState::Reason::TRANSMITTER, s.active_reasons());

    s.evaluate(false, false, false, true);
    TEST_ASSERT_EQUAL(SafetyState::Reason::NOT_CONFIGURED, s.active_reasons());

    s.evaluate(false, true, true, true);
    TEST_ASSERT_EQUAL(SafetyState::Reason::SLOW_LOOP, s.active_reasons());

    s.evaluate(false, true, false, false);
=======
namespace {

SafetyState make_settled_safety_state() {
    host_fake_micros = 0;
    SafetyState s;
    s.evaluate(false, true, false, true);
    host_fake_micros = GIMBAL_POWER_SETTLE_US;
    s.evaluate(false, true, false, true);
    return s;
}

} // namespace

void test_input_transmitter() {
    SafetyState s = make_settled_safety_state();
    uint8_t mask = s.evaluate(true, true, false, true);
    TEST_ASSERT_EQUAL(SafetyState::Reason::TRANSMITTER, mask);
    TEST_ASSERT_EQUAL(SafetyState::Reason::TRANSMITTER, s.active_reasons());
}

void test_input_not_configured() {
    SafetyState s = make_settled_safety_state();
    uint8_t mask = s.evaluate(false, false, false, true);
    TEST_ASSERT_EQUAL(SafetyState::Reason::NOT_CONFIGURED, mask);
    TEST_ASSERT_EQUAL(SafetyState::Reason::NOT_CONFIGURED, s.active_reasons());
}

void test_input_slow_loop() {
    SafetyState s = make_settled_safety_state();
    uint8_t mask = s.evaluate(false, true, true, true);
    TEST_ASSERT_EQUAL(SafetyState::Reason::SLOW_LOOP, mask);
    TEST_ASSERT_EQUAL(SafetyState::Reason::SLOW_LOOP, s.active_reasons());
}

void test_input_gimbal_power_off() {
    SafetyState s = make_settled_safety_state();
    uint8_t mask = s.evaluate(false, true, false, false);
    TEST_ASSERT_EQUAL(SafetyState::Reason::GIMBAL_POWER_OFF, mask);
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    TEST_ASSERT_EQUAL(SafetyState::Reason::GIMBAL_POWER_OFF, s.active_reasons());
}

void test_all_bad_at_once() {
    host_fake_micros = 0;
    SafetyState s;
<<<<<<< HEAD
    s.evaluate(true, false, true, false);

=======
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    uint8_t all = SafetyState::Reason::TRANSMITTER |
                  SafetyState::Reason::NOT_CONFIGURED |
                  SafetyState::Reason::SLOW_LOOP |
                  SafetyState::Reason::GIMBAL_POWER_OFF;

<<<<<<< HEAD
=======
    uint8_t mask = s.evaluate(true, false, true, false);
    TEST_ASSERT_EQUAL(all, mask);
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    TEST_ASSERT_EQUAL(all, s.active_reasons());
}

void test_gimbal_power_settling() {
    host_fake_micros = 0;
    SafetyState s;
<<<<<<< HEAD
    s.evaluate(false, true, false, true);
=======
    uint8_t mask = s.evaluate(false, true, false, true);
    TEST_ASSERT_TRUE(mask & SafetyState::Reason::GIMBAL_POWER_SETTLING);
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    TEST_ASSERT_TRUE(s.active_reasons() & SafetyState::Reason::GIMBAL_POWER_SETTLING);
}

void test_gimbal_settled_and_armed() {
<<<<<<< HEAD
    host_fake_micros = 0;
    SafetyState s;

    s.evaluate(false, true, false, true);
    host_fake_micros = GIMBAL_POWER_SETTLE_US;
    s.evaluate(false, true, false, true);

=======
    SafetyState s = make_settled_safety_state();
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    TEST_ASSERT_FALSE(s.active_reasons() & SafetyState::Reason::GIMBAL_POWER_SETTLING);
    TEST_ASSERT_TRUE(s.motors_armed());
}

void test_power_reset_restarts_timer() {
<<<<<<< HEAD
    host_fake_micros = 0;
    SafetyState s;

    // arm first
    s.evaluate(false, true, false, true);
    host_fake_micros = GIMBAL_POWER_SETTLE_US;
    s.evaluate(false, true, false, true);
=======
    SafetyState s = make_settled_safety_state();
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    TEST_ASSERT_TRUE(s.motors_armed());

    // turn off and back on
    s.evaluate(false, true, false, false);
    host_fake_micros = 4000000;
<<<<<<< HEAD
    s.evaluate(false, true, false, true);

=======
    uint8_t mask = s.evaluate(false, true, false, true);

    TEST_ASSERT_TRUE(mask & SafetyState::Reason::GIMBAL_POWER_SETTLING);
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    TEST_ASSERT_TRUE(s.active_reasons() & SafetyState::Reason::GIMBAL_POWER_SETTLING);
    TEST_ASSERT_FALSE(s.motors_armed());
}

<<<<<<< HEAD
void test_reasons_to_string() {
    host_fake_micros = 0;
    char buf[SafetyState::REASON_STR_LEN];

    SafetyState::reasons_to_string(SafetyState::Reason::NONE, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("none", buf);

=======
void test_reasons_to_string_none() {
    char buf[SafetyState::REASON_STR_LEN];
    SafetyState::reasons_to_string(SafetyState::Reason::NONE, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("none", buf);
}

void test_reasons_to_string_multiple() {
    char buf[SafetyState::REASON_STR_LEN];
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    uint8_t reasons = SafetyState::Reason::TRANSMITTER | SafetyState::Reason::SLOW_LOOP;
    SafetyState::reasons_to_string(reasons, buf, sizeof(buf));
    TEST_ASSERT_NOT_NULL(strstr(buf, "transmitter"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "slow-loop"));
<<<<<<< HEAD

    // check small buffer doesn't overflow
=======
}

void test_reasons_to_string_small_buffer() {
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    char small[5];
    memset(small, 'A', sizeof(small));
    SafetyState::reasons_to_string(SafetyState::Reason::TRANSMITTER, small, sizeof(small));
    TEST_ASSERT_EQUAL('\0', small[4]);
}

void setup() {
    UNITY_BEGIN();
<<<<<<< HEAD
    RUN_TEST(test_individual_inputs);
=======
    RUN_TEST(test_input_transmitter);
    RUN_TEST(test_input_not_configured);
    RUN_TEST(test_input_slow_loop);
    RUN_TEST(test_input_gimbal_power_off);
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    RUN_TEST(test_all_bad_at_once);
    RUN_TEST(test_gimbal_power_settling);
    RUN_TEST(test_gimbal_settled_and_armed);
    RUN_TEST(test_power_reset_restarts_timer);
<<<<<<< HEAD
    RUN_TEST(test_reasons_to_string);
=======
    RUN_TEST(test_reasons_to_string_none);
    RUN_TEST(test_reasons_to_string_multiple);
    RUN_TEST(test_reasons_to_string_small_buffer);
>>>>>>> e5b6eb45 (test(safety): split unit tests and align host headers with review)
    UNITY_END();
}

void loop() {}