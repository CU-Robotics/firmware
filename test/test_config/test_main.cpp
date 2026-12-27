#include <memory>
#include <unity.h>

#include "comms/data/hive_data.hpp"

static int teensy_resets = 0;
extern "C" void reset_teensy(void) { teensy_resets++; }

namespace {

void send_start(Comms::HiveData &hive, uint32_t num_sections) {
    Cfg::ConfigStart start;
    start.num_config_sections = num_sections;
    hive.set_data(&start);
}

void send_motors(Comms::HiveData &hive, int count) {
    for (int i = 0; i < count; i++) {
        Cfg::Motor motor;
        motor.type_label = Comms::TypeLabel::MotorConfig;
        hive.set_data(&motor);
    }
}

} // namespace

void test_configured_after_all_sections() {
    auto hive = std::make_unique<Comms::HiveData>();
    send_start(*hive, 3);
    send_motors(*hive, 2);
    TEST_ASSERT_FALSE(hive->config.is_configured());
    send_motors(*hive, 1);
    TEST_ASSERT_TRUE(hive->config.is_configured());
}

// hive-rs#127: 6 sections from a first attempt and all 38 from the next were counted as 44 of 38
void test_start_drops_sections_of_earlier_attempt() {
    auto hive = std::make_unique<Comms::HiveData>();
    send_start(*hive, 38);
    send_motors(*hive, 6);
    send_start(*hive, 38);
    TEST_ASSERT_EQUAL_UINT32(0, hive->config.num_sections_received);
    send_motors(*hive, 38);
    TEST_ASSERT_TRUE(hive->config.is_configured());
    TEST_ASSERT_EQUAL_size_t(38, hive->config.motors.size());
    TEST_ASSERT_EQUAL_INT(0, teensy_resets);
}

// #231: a config that arrives twice was counted as 72 of 36
void test_sections_after_configured_are_ignored() {
    auto hive = std::make_unique<Comms::HiveData>();
    send_start(*hive, 36);
    send_motors(*hive, 72);
    TEST_ASSERT_TRUE(hive->config.is_configured());
    TEST_ASSERT_EQUAL_size_t(36, hive->config.motors.size());
}

void test_start_after_configured_resets_teensy() {
    auto hive = std::make_unique<Comms::HiveData>();
    send_start(*hive, 1);
    send_motors(*hive, 1);
    send_start(*hive, 1);
    TEST_ASSERT_EQUAL_INT(1, teensy_resets);
}

void test_stalls_only_after_timeout_without_packets() {
    auto hive = std::make_unique<Comms::HiveData>();
    host_fake_micros = 3 * Cfg::CONFIG_STALL_TIMEOUT_US;
    TEST_ASSERT_FALSE(hive->config.is_stalled(micros())); // still waiting for a start

    send_start(*hive, 3);
    host_fake_micros += Cfg::CONFIG_STALL_TIMEOUT_US;
    TEST_ASSERT_FALSE(hive->config.is_stalled(micros()));
    send_motors(*hive, 1);
    host_fake_micros += Cfg::CONFIG_STALL_TIMEOUT_US;
    TEST_ASSERT_FALSE(hive->config.is_stalled(micros()));
    host_fake_micros += 1;
    TEST_ASSERT_TRUE(hive->config.is_stalled(micros()));

    send_motors(*hive, 2);
    host_fake_micros += 2 * Cfg::CONFIG_STALL_TIMEOUT_US;
    TEST_ASSERT_FALSE(hive->config.is_stalled(micros())); // configured
}

void setup() {
    UNITY_BEGIN();
    RUN_TEST(test_configured_after_all_sections);
    RUN_TEST(test_start_drops_sections_of_earlier_attempt);
    RUN_TEST(test_sections_after_configured_are_ignored);
    RUN_TEST(test_start_after_configured_resets_teensy);
    RUN_TEST(test_stalls_only_after_timeout_without_packets);
    UNITY_END();
}

void loop() {}
