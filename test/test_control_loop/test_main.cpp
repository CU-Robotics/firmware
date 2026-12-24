#include <Arduino.h>
#include <memory>
#include <vector>

#include "controls/control_loop.hpp"
#include "fake_can_bus.hpp"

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

// The robot in these tests has no sensors.
struct NoSensors : SensorSources {
    std::shared_ptr<EncoderSource> get_encoder(Cfg::SensorName) override { return nullptr; }
    std::shared_ptr<GyroSource> get_gyro(Cfg::SensorName) override { return nullptr; }
};

// A control loop with no estimators or controllers: estimates only change through override_estimates. It has one motor,
// the first C620 on bus 0.
struct Rig {
    Cfg::RobotConfig config{};
    FakeCanBusses busses;
    CANManager can{busses.all()};
    NoSensors sensors;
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
        Cfg::Motor motor;
        motor.motor_name = Cfg::MotorName::Chassis1;
        motor.motor_type = Cfg::MotorType::M3508;
        motor.motor_controller_type = Cfg::MotorControllerType::C620;
        motor.physical_bus = 0;
        motor.physical_id = 1;
        config.motors = {motor};
        can.init(config.motors);
        busses.clear();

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

    // whether the last frames written command the motor to stop
    bool motor_stopped() {
        const CAN_message_t &command = busses[0].sent.at(busses[0].sent.size() - 2);
        return command.id == 0x200 && command.buf[0] == 0 && command.buf[1] == 0;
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

} // namespace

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
    auto motor = rig.can.get_motor_by_name(Cfg::MotorName::Chassis1);
    rig.step(hive());
    motor->write_motor_torque(0.5f);
    TEST_ASSERT_FALSE(rig.loop->motors_armed());
    TEST_ASSERT_FALSE(rig.loop->check_safety(ready()));
    TEST_ASSERT_EQUAL_size_t(2, rig.busses[0].sent.size());
    TEST_ASSERT_TRUE(rig.motor_stopped());

    // armed, writing is left to the caller
    host_fake_micros += GIMBAL_POWER_SETTLE_US;
    motor->write_motor_torque(0.5f);
    TEST_ASSERT_TRUE(rig.loop->check_safety(ready()));
    TEST_ASSERT_TRUE(rig.loop->motors_armed());
    TEST_ASSERT_EQUAL_size_t(2, rig.busses[0].sent.size());
    rig.can.write();
    TEST_ASSERT_FALSE(rig.motor_stopped());

    SafetyInputs inputs = ready();
    inputs.slow_loop = true;
    TEST_ASSERT_FALSE(rig.loop->check_safety(inputs));
    TEST_ASSERT_EQUAL_HEX16(Reason::SLOW_LOOP, rig.loop->safety().active_reasons());
    TEST_ASSERT_EQUAL_size_t(6, rig.busses[0].sent.size());
    TEST_ASSERT_TRUE(rig.motor_stopped());
}

void test_robots_in_one_process_are_independent() {
    Rig armed;
    Rig disarmed;
    armed.loop->check_safety(ready());
    host_fake_micros += GIMBAL_POWER_SETTLE_US;
    TEST_ASSERT_TRUE(armed.loop->check_safety(ready()));
    TEST_ASSERT_FALSE(disarmed.loop->check_safety(SafetyInputs{}));
    TEST_ASSERT_TRUE(armed.loop->motors_armed());
    TEST_ASSERT_EQUAL_HEX16(0, armed.loop->safety().active_reasons());
    TEST_ASSERT_TRUE(disarmed.loop->safety().active_reasons() & Reason::NOT_CONFIGURED);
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
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5 * (PI / 4 - 0.5),
                             rig.loop->targets()[StateName::ChassisHeading].get_velocity());
}

void setup() {
    UNITY_BEGIN();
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
    RUN_TEST(test_robots_in_one_process_are_independent);
    RUN_TEST(test_each_safety_input_reaches_its_reason);
    RUN_TEST(test_fast_mode_turns_to_the_nearest_diagonal);
    RUN_TEST(test_fast_mode_engages_with_hysteresis);
    RUN_TEST(test_the_loop_applies_fast_mode_only_when_asked);
    UNITY_END();
}
