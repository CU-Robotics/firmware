#include <Arduino.h>
#include "sensors/buff_encoder.hpp"
#include "sensors/two_gear_yaw.hpp"
#include <unity.h>

// OG dummy sensor rocko tests

class DummySensor : public Sensor {
  public:
    void read() override { read_called_ = true; }
    void init() override { init_called_ = true; }
    void send_to_comms() const override { send_called_ = true; }

    bool was_read_called() const { return read_called_; }
    bool was_init_called() const { return init_called_; }
    bool was_send_to_comms_called() const { return send_called_; }

  private:
    bool read_called_ = false;
    bool init_called_ = false;
    mutable bool send_called_ = false;
};

void test_sensor_read_called() {
    DummySensor sensor;
    sensor.read();
    TEST_ASSERT_TRUE(sensor.was_read_called());
}

void test_sensor_init_called() {
    DummySensor sensor;
    sensor.init();
    TEST_ASSERT_TRUE(sensor.was_init_called());
}

void test_send_to_comms_called() {
    DummySensor sensor;
    sensor.send_to_comms();
    TEST_ASSERT_TRUE(sensor.was_send_to_comms_called());
}

void test_sensor_life_cycle() {
    DummySensor sensor;
    sensor.init();
    sensor.read();
    sensor.send_to_comms();

    TEST_ASSERT_TRUE(sensor.was_init_called());
    TEST_ASSERT_TRUE(sensor.was_read_called());
    TEST_ASSERT_TRUE(sensor.was_send_to_comms_called());
}

// Shared buff encoder SPI bus: MISO=12, MOSI=11, SCK=13

static Cfg::BuffEncoder make_yaw_encoder_cfg() {
    Cfg::BuffEncoder cfg{};
    cfg.spi_cs = 37;
    cfg.spi_miso = 12;
    cfg.spi_mosi = 11;
    cfg.spi_sck  = 13;
    cfg.encoder_name = Cfg::SensorName::YawBuffEncoder;
    return cfg;
}

static Cfg::BuffEncoder make_pitch_encoder_cfg() {
    Cfg::BuffEncoder cfg{};
    cfg.spi_cs = 28;
    cfg.spi_miso = 12;
    cfg.spi_mosi = 11;
    cfg.spi_sck = 13;
    cfg.encoder_name = Cfg::SensorName::PitchBuffEncoder;
    return cfg;
}

static Cfg::BuffEncoder make_feeder_encoder_cfg() {
    Cfg::BuffEncoder cfg{};
    cfg.spi_cs = 9;
    cfg.spi_miso = 12;
    cfg.spi_mosi = 11;
    cfg.spi_sck = 13;
    cfg.encoder_name = Cfg::SensorName::FeederBuffEncoder;
    return cfg;
}

void test_yaw_encoder_init() {
    auto cfg = make_yaw_encoder_cfg();
    BuffEncoder encoder(cfg);
    encoder.init();
    TEST_ASSERT_EQUAL(Cfg::SensorName::YawBuffEncoder, encoder.get_name());
}

void test_pitch_encoder_init() {
    auto cfg = make_pitch_encoder_cfg();
    BuffEncoder encoder(cfg);
    encoder.init();
    TEST_ASSERT_EQUAL(Cfg::SensorName::PitchBuffEncoder, encoder.get_name());
}

void test_feeder_encoder_init() {
    auto cfg = make_feeder_encoder_cfg();
    BuffEncoder encoder(cfg);
    encoder.init();
    TEST_ASSERT_EQUAL(Cfg::SensorName::FeederBuffEncoder, encoder.get_name());
}

/*
void test_yaw_encoder_read_returns_finite_float() {
    auto cfg = make_yaw_encoder_cfg();
    BuffEncoder encoder(cfg);
    encoder.init();
    encoder.read();
    float angle = encoder.get_angle();
    TEST_ASSERT_FALSE(isnan(angle));
    TEST_ASSERT_FALSE(isinf(angle));
}
*/

void test_pitch_encoder_read_returns_finite_float() {
    auto cfg = make_pitch_encoder_cfg();
    BuffEncoder encoder(cfg);
    encoder.init();
    encoder.read();
    float angle = encoder.get_angle();
    TEST_ASSERT_FALSE(isnan(angle));
    TEST_ASSERT_FALSE(isinf(angle));
}

void test_all_zero_read_is_not_valid() {
    auto cfg = make_pitch_encoder_cfg();
    BuffEncoder encoder(cfg);
    encoder.read(); // the SPI stub leaves the receive buffer at zero
    TEST_ASSERT_FALSE(encoder.is_last_read_valid());
}

// Angle of a gear with this many teeth after the yaw has turned, as its encoder would read it (0 to 2 PI)
static float gear_angle(double yaw, int teeth, double error_teeth = 0.0) {
    double turns = (yaw / (2.0 * PI) * TwoGearYaw::YAW_TEETH + error_teeth) / teeth;
    return static_cast<float>((turns - floor(turns)) * 2.0 * PI);
}

static void update_at(TwoGearYaw &decoder, double yaw, bool fine_valid = true, bool section_valid = true,
                      double section_error = 0.0) {
    decoder.update(gear_angle(yaw, TwoGearYaw::FINE_TEETH), fine_valid,
                   gear_angle(yaw, TwoGearYaw::SECTION_TEETH, section_error), section_valid);
}

static void lock_at(TwoGearYaw &decoder, double yaw) {
    for (uint32_t i = 0; i < TwoGearYaw::READS_TO_LOCK; i++) {
        update_at(decoder, yaw);
    }
}

static void assert_yaw(double expected, const TwoGearYaw &decoder) {
    TEST_ASSERT_TRUE(decoder.is_locked());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, static_cast<float>(remainder(decoder.get_angle() - expected, 2.0 * PI)));
}

void test_two_gear_yaw_power_on_anywhere() {
    // several full turns each way, with the gears up to 0.3 teeth out of step
    for (int i = -5000; i <= 5000; i++) {
        double yaw = i * 0.0051;
        TwoGearYaw decoder;
        for (uint32_t n = 0; n < TwoGearYaw::READS_TO_LOCK; n++) {
            TEST_ASSERT_FALSE(decoder.is_locked());
            update_at(decoder, yaw, true, true, (i % 7) * 0.05);
        }
        assert_yaw(yaw, decoder);
    }
}

void test_two_gear_yaw_does_not_lock_on_bad_reads() {
    TwoGearYaw decoder;
    for (int i = 0; i < 100; i++) {
        update_at(decoder, 1.0, i % 5 != 0); // fine encoder keeps dropping out
    }
    TEST_ASSERT_FALSE(decoder.is_locked());
    for (int i = 0; i < 100; i++) {
        update_at(decoder, 1.0, true, true, 0.5); // gears half a tooth out of step
    }
    TEST_ASSERT_FALSE(decoder.is_locked());
}

void test_two_gear_yaw_follows_without_section_encoder() {
    TwoGearYaw decoder;
    lock_at(decoder, 0.0);
    // 15 rad/s at 1 kHz, both ways through several turns, section encoder dead
    for (int i = 0; i <= 2000; i++) {
        update_at(decoder, i * 0.015, true, false);
        assert_yaw(i * 0.015, decoder);
    }
    for (int i = 2000; i >= -2000; i--) {
        update_at(decoder, i * 0.015, true, false);
        assert_yaw(i * 0.015, decoder);
    }
}

void test_two_gear_yaw_dropouts() {
    TwoGearYaw decoder;
    lock_at(decoder, 1.0);

    // short dropout while turning: holds, then carries on
    for (uint32_t i = 0; i < TwoGearYaw::MAX_MISSED_READS; i++) {
        update_at(decoder, 1.0 + i * 0.015, false);
        assert_yaw(1.0, decoder);
    }
    update_at(decoder, 1.3);
    assert_yaw(1.3, decoder);

    // long dropout: unlocks, then finds the yaw again wherever it ended up
    for (uint32_t i = 0; i <= TwoGearYaw::MAX_MISSED_READS; i++) {
        update_at(decoder, 1.3, false);
    }
    TEST_ASSERT_FALSE(decoder.is_locked());
    lock_at(decoder, 4.0);
    assert_yaw(4.0, decoder);
}

void test_two_gear_yaw_reports_slipped_gear() {
    TwoGearYaw decoder;
    lock_at(decoder, 2.0);
    for (int i = 0; i < 100; i++) {
        update_at(decoder, 2.0, true, true, 1.0); // section gear skipped one tooth
    }
    assert_yaw(2.0, decoder); // yaw doesn't jump
    TEST_ASSERT_EQUAL(100, decoder.get_disagreements());
}

void setup() {
    delay(2000);
    SPI.begin();

    UNITY_BEGIN();

    RUN_TEST(test_sensor_read_called);
    RUN_TEST(test_sensor_init_called);
    RUN_TEST(test_send_to_comms_called);
    RUN_TEST(test_sensor_life_cycle);

    RUN_TEST(test_yaw_encoder_init);
    RUN_TEST(test_pitch_encoder_init);
    RUN_TEST(test_feeder_encoder_init);
    //RUN_TEST(test_yaw_encoder_read_returns_finite_float);
    RUN_TEST(test_pitch_encoder_read_returns_finite_float);
    RUN_TEST(test_all_zero_read_is_not_valid);

    RUN_TEST(test_two_gear_yaw_power_on_anywhere);
    RUN_TEST(test_two_gear_yaw_does_not_lock_on_bad_reads);
    RUN_TEST(test_two_gear_yaw_follows_without_section_encoder);
    RUN_TEST(test_two_gear_yaw_dropouts);
    RUN_TEST(test_two_gear_yaw_reports_slipped_gear);

    UNITY_END();
}

void loop() {}
