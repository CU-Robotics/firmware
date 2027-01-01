#include <Arduino.h>
#include <memory>
#include <vector>

#include "controls/control_loop.hpp"

// last, because it defines isnan and isinf as macros
#include <unity.h>

using Cfg::StateName;

namespace {

Cfg::State make_state(StateName name, Cfg::StateOrder governor_type) {
    Cfg::State state;
    state.name = name;
    state.governor_type = governor_type;
    state.reference_limits.position = {-1000, 1000};
    state.reference_limits.velocity = {-100, 100};
    state.reference_limits.acceleration = {-100, 100};
    return state;
}

// A control loop with no estimators or controllers: estimates only change through override_estimates.
struct Rig {
    Cfg::RobotConfig config{};
    CANManager can;
    SensorManager sensors;
    RefData ref;
    std::unique_ptr<ControlLoop> loop;

    explicit Rig(std::vector<StateName> feeders = {StateName::Feeder}) {
        config.states = {make_state(StateName::ChassisX, Cfg::StateOrder::Velocity),
                         make_state(StateName::ChassisY, Cfg::StateOrder::Velocity),
                         make_state(StateName::ChassisHeading, Cfg::StateOrder::Velocity),
                         make_state(StateName::GimbalYaw, Cfg::StateOrder::Position)};
        for (StateName name : feeders) {
            config.states.push_back(make_state(name, Cfg::StateOrder::Position));
        }
        loop = std::make_unique<ControlLoop>(config.states);
        loop->init(config, sensors, can, ref);
    }

    void set_estimate(StateName name, float position) {
        RobotStateArray estimates = loop->estimates();
        estimates[name].set_position(position);
        loop->override_estimates(estimates);
    }

    void step(const ControlInputs &inputs) {
        host_fake_micros += 1000;
        loop->update_estimates();
        loop->update_controls(inputs);
    }

    float reference(StateName name) { return loop->references()[name].get_position(); }
};

ControlInputs hive() {
    ControlInputs inputs;
    inputs.hive_mode = true;
    return inputs;
}

ControlInputs teensy() {
    ControlInputs inputs;
    inputs.teensy_mode = true;
    return inputs;
}

SafetyInputs ready() {
    SafetyInputs inputs;
    inputs.configured = true;
    inputs.gimbal_power = true;
    return inputs;
}

struct FakeMotor : Motor {
    FakeMotor() : Motor(Cfg::Motor{}) {}
    void init() override {}
    int read(CAN_message_t &) override { return 0; }
    int write(CAN_message_t &) const override { return 0; }
    void zero_motor() override {}
    void execute_motor_torque_command(float) override {}
};

struct FakeEncoder : Sensor, EncoderSource {
    explicit FakeEncoder(float angle) : angle(angle) {}
    void init() override {}
    void read() override {}
    void send_to_comms() const override {}
    float get_angle() const override { return angle; }
    float angle;
};

// An IMU turning about its z axis
struct FakeGyro : Sensor, GyroSource {
    explicit FakeGyro(float rate) : rate(rate) {}
    void init() override {}
    void read() override {}
    void send_to_comms() const override {}
    float get_gyro_X() override { return 0; }
    float get_gyro_Y() override { return 0; }
    float get_gyro_Z() override { return rate; }
    float rate;
};

// A control loop with the gimbal and chassis estimator, turning at 0.5 rad/s with the yaw encoder at 0.3 rad
struct GimbalRig {
    Cfg::RobotConfig config{};
    CANManager can;
    SensorManager sensors;
    RefData ref;
    std::unique_ptr<ControlLoop> loop;

    explicit GimbalRig(bool has_pitch) {
        using StateUse = Cfg::GenericEstimatorStateUse;
        using SensorUse = Cfg::GenericSensorUse;
        Cfg::Estimator estimator{};
        estimator.estimator_type = Cfg::EstimatorType::GimbalAndChassis;
        auto use_state = [&](StateUse use, StateName name, Cfg::StateOrder governor_type) {
            estimator.generic_state_uses_to_names[static_cast<size_t>(use)] = name;
            Cfg::State state = make_state(name, governor_type);
            state.physical_limits = state.reference_limits;
            // the chassis heading's velocity jumps on the first loop, if the yaw encoder isn't at 0
            state.max_error_exceed_time_us = 100000;
            config.states.push_back(state);
        };
        auto use_sensor = [&](SensorUse use, Cfg::SensorName name, std::shared_ptr<Sensor> sensor) {
            estimator.generic_sensor_uses_to_names[static_cast<size_t>(use)] = name;
            sensors.sensors[name] = sensor;
        };
        use_state(StateUse::ChassisX, StateName::ChassisX, Cfg::StateOrder::Velocity);
        use_state(StateUse::ChassisY, StateName::ChassisY, Cfg::StateOrder::Velocity);
        use_state(StateUse::ChassisHeading, StateName::ChassisHeading, Cfg::StateOrder::Velocity);
        use_state(StateUse::GimbalYaw, StateName::GimbalYaw, Cfg::StateOrder::Position);
        use_sensor(SensorUse::YawBuffEncoder, Cfg::SensorName::YawBuffEncoder, std::make_shared<FakeEncoder>(0.3f));
        use_sensor(SensorUse::YawIcmImu, Cfg::SensorName::YawIcmImu, std::make_shared<FakeGyro>(0.5f));
        if (has_pitch) {
            use_state(StateUse::GimbalPitch, StateName::GimbalPitch, Cfg::StateOrder::Position);
            use_sensor(SensorUse::PitchBuffEncoder, Cfg::SensorName::PitchBuffEncoder,
                       std::make_shared<FakeEncoder>(0.2f));
        }

        const Cfg::MotorName wheels[] = {Cfg::MotorName::Chassis1, Cfg::MotorName::Chassis2, Cfg::MotorName::Chassis3,
                                         Cfg::MotorName::Chassis4};
        for (size_t i = 0; i < 4; i++) {
            estimator.generic_motor_uses_to_names[i] = wheels[i];
            can.motors[wheels[i]] = std::make_shared<FakeMotor>();
        }

        estimator.sensor_info.yaw_axis_vector[2] = 1;
        estimator.sensor_info.pitch_axis_vector[0] = 1;
        estimator.sensor_info.yaw_encoder_direction = 1;
        estimator.sensor_info.pitch_encoder_direction = 1;
        estimator.sensor_info.chassis_x_to_motor_rad = 1;
        estimator.sensor_info.chassis_y_to_motor_rad = 1;
        estimator.sensor_info.chassis_rad_to_motor_rad = 1;
        config.estimators.push_back(estimator);

        loop = std::make_unique<ControlLoop>(config.states);
        loop->init(config, sensors, can, ref);
    }

    void run_for_a_second() {
        for (int i = 0; i < 1000; i++) {
            host_fake_micros += 1000;
            loop->update_estimates();
            loop->update_controls(hive());
        }
    }

    float estimate(StateName name) { return loop->estimates()[name].get_position(); }
};

} // namespace

// Estimates

void test_gimbal_estimator_reads_the_pitch_encoder() {
    GimbalRig rig(true);
    rig.run_for_a_second();
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.2f, rig.estimate(StateName::GimbalPitch));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, rig.estimate(StateName::GimbalYaw));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.3f, rig.estimate(StateName::ChassisHeading));
}

void test_gimbal_estimator_runs_without_a_pitch() {
    GimbalRig rig(false);
    rig.run_for_a_second();
    TEST_ASSERT_FALSE(rig.loop->estimates().has_state(StateName::GimbalPitch));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, rig.estimate(StateName::GimbalYaw));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.3f, rig.estimate(StateName::ChassisHeading));
}

// References

void test_references_start_at_the_estimates() {
    Rig rig;
    rig.set_estimate(StateName::GimbalYaw, 2.0f);
    rig.loop->targets()[StateName::GimbalYaw].set_position(3.0f);
    rig.step(hive());
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f, rig.reference(StateName::GimbalYaw));
}

void test_references_move_to_the_targets() {
    Rig rig;
    rig.loop->targets()[StateName::GimbalYaw].set_position(1.0f);
    for (int i = 0; i < 1000; i++) {
        rig.step(hive());
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 1.0f, rig.reference(StateName::GimbalYaw));
}

void test_mode_change_restarts_references_from_the_estimates() {
    Rig rig;
    rig.step(hive());
    rig.set_estimate(StateName::GimbalYaw, 0.5f);
    rig.step(hive());
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, rig.reference(StateName::GimbalYaw));

    ControlInputs inputs = teensy();
    inputs.mode_changed = true;
    rig.step(inputs);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, rig.reference(StateName::GimbalYaw));
}

void test_hive_targets_are_taken_whole() {
    Rig rig;
    State::Raw states[NUM_STATES] = {};
    states[static_cast<size_t>(StateName::GimbalYaw)].position = 0.25f;
    states[static_cast<size_t>(StateName::ChassisX)].velocity = 1.5f;
    states[static_cast<size_t>(StateName::Feeder)].position = 7.0f;
    rig.loop->set_hive_targets(states);
    TEST_ASSERT_EQUAL_FLOAT(0.25f, rig.loop->targets()[StateName::GimbalYaw].get_position());
    TEST_ASSERT_EQUAL_FLOAT(1.5f, rig.loop->targets()[StateName::ChassisX].get_velocity());
    TEST_ASSERT_EQUAL_FLOAT(7.0f, rig.loop->last_feed());
}

// Feeder

void test_jammed_feeder_recovers_in_hive_mode() {
    Rig rig;
    rig.step(hive());
    rig.loop->targets()[StateName::Feeder].set_position(2.5f);
    rig.step(hive());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.0f, rig.reference(StateName::Feeder));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, rig.loop->feed());
}

void test_jammed_feeder_recovers_in_teensy_mode_from_the_manual_feed() {
    Rig rig;
    rig.step(teensy());
    rig.loop->targets()[StateName::Feeder].set_position(2.5f);
    rig.step(teensy());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, rig.reference(StateName::Feeder));

    rig.loop->feed() = 2.5f;
    rig.step(teensy());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.0f, rig.reference(StateName::Feeder));
}

void test_feeder_two_balls_behind_is_not_jammed() {
    Rig rig;
    rig.step(hive());
    rig.loop->targets()[StateName::Feeder].set_position(2.0f);
    rig.step(hive());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, rig.reference(StateName::Feeder));
}

void test_disarmed_feeder_holds_and_snaps_the_manual_feed() {
    Rig rig;
    rig.set_estimate(StateName::Feeder, 3.1f);
    rig.step(hive());
    rig.loop->check_safety(SafetyInputs{});
    TEST_ASSERT_EQUAL_FLOAT(3.0f, rig.loop->feed());

    rig.set_estimate(StateName::Feeder, 3.3f);
    rig.step(hive());
    rig.loop->check_safety(SafetyInputs{});
    TEST_ASSERT_EQUAL_FLOAT(4.0f, rig.loop->feed());
    TEST_ASSERT_EQUAL_FLOAT(4.0f, rig.loop->last_feed());

    rig.loop->targets()[StateName::Feeder].set_position(3.3f);
    rig.step(hive());
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.3f, rig.reference(StateName::Feeder));
}

void test_lower_feeder_sets_the_manual_feed() {
    Rig rig({StateName::Feeder, StateName::LowerFeeder});
    RobotStateArray estimates = rig.loop->estimates();
    estimates[StateName::Feeder].set_position(8.0f);
    estimates[StateName::LowerFeeder].set_position(5.0f);
    rig.loop->override_estimates(estimates);
    rig.step(hive());
    rig.loop->check_safety(SafetyInputs{});
    TEST_ASSERT_EQUAL_FLOAT(5.0f, rig.loop->feed());
}

void test_a_robot_without_a_feeder_runs() {
    Rig rig({});
    State::Raw states[NUM_STATES] = {};
    rig.loop->set_hive_targets(states);
    rig.step(hive());
    TEST_ASSERT_FALSE(rig.loop->check_safety(SafetyInputs{}));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.loop->feed());
}

// Safety

void test_motors_are_zeroed_only_while_disarmed() {
    Rig rig;
    rig.step(hive());
    TEST_ASSERT_FALSE(rig.loop->motors_armed());
    TEST_ASSERT_FALSE(rig.loop->check_safety(ready()));
    TEST_ASSERT_EQUAL_INT(1, rig.can.zero_calls);

    host_fake_micros += GIMBAL_POWER_SETTLE_US;
    TEST_ASSERT_TRUE(rig.loop->check_safety(ready()));
    TEST_ASSERT_TRUE(rig.loop->motors_armed());
    TEST_ASSERT_EQUAL_INT(1, rig.can.zero_calls);

    SafetyInputs inputs = ready();
    inputs.slow_loop = true;
    TEST_ASSERT_FALSE(rig.loop->check_safety(inputs));
    TEST_ASSERT_EQUAL_HEX16(Reason::SLOW_LOOP, rig.loop->safety().active_reasons());
    TEST_ASSERT_EQUAL_INT(2, rig.can.zero_calls);
}

void test_each_safety_input_reaches_its_reason() {
    Rig rig;
    SafetyInputs inputs = ready();
    inputs.pre_flight_flags = Reason::FAST_MODE;
    rig.loop->check_safety(inputs);
    TEST_ASSERT_TRUE(rig.loop->safety().active_reasons() & Reason::FAST_MODE);

    inputs = ready();
    inputs.transmitter_safety = true;
    rig.loop->check_safety(inputs);
    TEST_ASSERT_TRUE(rig.loop->safety().active_reasons() & Reason::TRANSMITTER);

    inputs = ready();
    inputs.configured = false;
    rig.loop->check_safety(inputs);
    TEST_ASSERT_TRUE(rig.loop->safety().active_reasons() & Reason::NOT_CONFIGURED);

    inputs = ready();
    inputs.gimbal_power = false;
    rig.loop->check_safety(inputs);
    TEST_ASSERT_TRUE(rig.loop->safety().active_reasons() & Reason::GIMBAL_POWER_OFF);
}

// Fast mode

void test_fast_mode_turns_to_the_nearest_diagonal() {
    Rig rig;
    RobotStateArray &targets = rig.loop->targets();
    bool engaged = false;
    targets[StateName::ChassisX].set_velocity(1.0f);

    // driving along 0, the nearest diagonal to 0.5 is pi / 4, at 5 rad/s per rad
    apply_fast_mode(targets, 0.5f, engaged);
    TEST_ASSERT_TRUE(engaged);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5 * (PI / 4 - 0.5), targets[StateName::ChassisHeading].get_velocity());

    apply_fast_mode(targets, -PI / 4, engaged);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, targets[StateName::ChassisHeading].get_velocity());
}

void test_fast_mode_engages_with_hysteresis() {
    Rig rig;
    RobotStateArray &targets = rig.loop->targets();
    bool engaged = false;
    targets[StateName::ChassisX].set_velocity(0.2f);
    apply_fast_mode(targets, 0.0f, engaged);
    TEST_ASSERT_FALSE(engaged);
    targets[StateName::ChassisX].set_velocity(0.4f);
    apply_fast_mode(targets, 0.0f, engaged);
    TEST_ASSERT_TRUE(engaged);
    targets[StateName::ChassisX].set_velocity(0.2f);
    apply_fast_mode(targets, 0.0f, engaged);
    TEST_ASSERT_TRUE(engaged);
    targets[StateName::ChassisX].set_velocity(0.05f);
    apply_fast_mode(targets, 0.0f, engaged);
    TEST_ASSERT_FALSE(engaged);
}

void test_the_loop_applies_fast_mode_only_when_asked() {
    Rig rig;
    rig.set_estimate(StateName::ChassisHeading, 0.5f);
    rig.loop->targets()[StateName::ChassisX].set_velocity(1.0f);
    rig.step(hive());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.loop->targets()[StateName::ChassisHeading].get_velocity());

    ControlInputs inputs = hive();
    inputs.fast_mode = true;
    rig.step(inputs);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5 * (PI / 4 - 0.5), rig.loop->targets()[StateName::ChassisHeading].get_velocity());
}

void setup() {
    UNITY_BEGIN();
    RUN_TEST(test_gimbal_estimator_reads_the_pitch_encoder);
    RUN_TEST(test_gimbal_estimator_runs_without_a_pitch);
    RUN_TEST(test_references_start_at_the_estimates);
    RUN_TEST(test_references_move_to_the_targets);
    RUN_TEST(test_mode_change_restarts_references_from_the_estimates);
    RUN_TEST(test_hive_targets_are_taken_whole);
    RUN_TEST(test_jammed_feeder_recovers_in_hive_mode);
    RUN_TEST(test_jammed_feeder_recovers_in_teensy_mode_from_the_manual_feed);
    RUN_TEST(test_feeder_two_balls_behind_is_not_jammed);
    RUN_TEST(test_disarmed_feeder_holds_and_snaps_the_manual_feed);
    RUN_TEST(test_lower_feeder_sets_the_manual_feed);
    RUN_TEST(test_a_robot_without_a_feeder_runs);
    RUN_TEST(test_motors_are_zeroed_only_while_disarmed);
    RUN_TEST(test_each_safety_input_reaches_its_reason);
    RUN_TEST(test_fast_mode_turns_to_the_nearest_diagonal);
    RUN_TEST(test_fast_mode_engages_with_hysteresis);
    RUN_TEST(test_the_loop_applies_fast_mode_only_when_asked);
    UNITY_END();
}
