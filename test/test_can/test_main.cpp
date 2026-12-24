#include <Arduino.h>
#include <cstring>
#include <vector>

#include "fake_can_bus.hpp"
#include "sensors/can/can_manager.hpp"

// last, because it defines isnan and isinf as macros
#include <unity.h>

using Cfg::MotorControllerType;
using Cfg::MotorName;
using Cfg::MotorType;

namespace {

Cfg::Motor make_motor(MotorName name, MotorControllerType controller, MotorType type, uint32_t bus, uint32_t id) {
    Cfg::Motor motor;
    motor.motor_name = name;
    motor.motor_controller_type = controller;
    motor.motor_type = type;
    motor.physical_bus = bus;
    motor.physical_id = id;
    return motor;
}

// The real CAN manager and drivers on fake busses, with init's own frames cleared unless asked for.
struct Rig {
    FakeCanBusses busses;
    CANManager can{busses.all()};

    explicit Rig(const std::vector<Cfg::Motor> &motors, bool keep_init_frames = false) {
        can.init(motors);
        if (!keep_init_frames) {
            busses.clear();
        }
    }
};

const Cfg::Motor WHEEL = make_motor(MotorName::Chassis1, MotorControllerType::C620, MotorType::M3508, 0, 1);
const Cfg::Motor YAW = make_motor(MotorName::Yaw1, MotorControllerType::C620, MotorType::M3508, 0, 6);
const Cfg::Motor GIM = make_motor(MotorName::Pitch1, MotorControllerType::GIM, MotorType::GIM3505, 1, 8);
const Cfg::Motor MG = make_motor(MotorName::Yaw2, MotorControllerType::MG, MotorType::UnsetMotorType, 2, 3);

float float_at(const uint8_t *bytes) {
    float value;
    std::memcpy(&value, bytes, sizeof(value));
    return value;
}

} // namespace

// Manager

void test_init_starts_every_bus_and_gives_up_on_silent_motors() {
    Rig rig({WHEEL}, true);
    for (size_t bus = 0; bus < CAN_NUM_BUSSES; bus++) {
        TEST_ASSERT_TRUE(rig.busses[bus].begun);
    }
    TEST_ASSERT_UINT32_WITHIN(5, 250, millis());
    // the init commands went out, only on the bus with a motor
    TEST_ASSERT_EQUAL_size_t(2, rig.busses[0].sent.size());
    TEST_ASSERT_EQUAL_size_t(0, rig.busses[1].sent.size());
}

void test_rm_motors_on_a_bus_share_two_frames() {
    Rig rig({WHEEL, YAW});
    rig.can.write_motor_torque_by_name(MotorName::Chassis1, 0.5f);
    rig.can.write_motor_torque_by_name(MotorName::Yaw1, -1.0f);
    TEST_ASSERT_EQUAL_size_t(0, rig.busses[0].sent.size());
    rig.can.write();

    TEST_ASSERT_EQUAL_size_t(2, rig.busses[0].sent.size());
    const CAN_message_t &low = rig.busses[0].sent[0];
    const CAN_message_t &high = rig.busses[0].sent[1];
    TEST_ASSERT_EQUAL_HEX32(0x200, low.id);
    TEST_ASSERT_EQUAL_INT16(8192, static_cast<int16_t>(low.buf[0] << 8 | low.buf[1]));
    TEST_ASSERT_EQUAL_HEX32(0x1FF, high.id);
    TEST_ASSERT_EQUAL_INT16(-16384, static_cast<int16_t>(high.buf[2] << 8 | high.buf[3]));
}

void test_feedback_goes_to_the_motor_with_its_id_and_bus() {
    Rig rig({WHEEL, YAW});
    // the ID the second motor has, on a bus it isn't on
    rig.busses[1].receive(0x206, {0, 0, 0x7F, 0xFF});
    // position 0x1234, 600 rpm, quarter torque, 40 C
    rig.busses[0].receive(0x206, {0x12, 0x34, 0x02, 0x58, 0x10, 0x00, 40});
    rig.can.read();

    const MotorState yaw = rig.can.get_motor_state_by_name(MotorName::Yaw1);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 600 * 2 * PI / 60, yaw.speed);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, yaw.torque);
    TEST_ASSERT_EQUAL_HEX16(0x1234, yaw.position);
    TEST_ASSERT_EQUAL_INT8(40, yaw.temperature);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rig.can.get_motor_state_by_name(MotorName::Chassis1).speed);
}

void test_zeroing_the_motors_sends_it() {
    Rig rig({WHEEL, GIM});
    rig.can.write_motor_torque_by_name(MotorName::Chassis1, 0.5f);
    rig.can.write_motor_torque_by_name(MotorName::Pitch1, 0.5f);
    rig.can.zero_all_motors();
    TEST_ASSERT_EQUAL_size_t(2, rig.busses[0].sent.size());
    TEST_ASSERT_EQUAL_HEX8(0, rig.busses[0].sent[0].buf[0]);
    TEST_ASSERT_EQUAL_size_t(1, rig.busses[1].sent.size());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, float_at(&rig.busses[1].sent[0].buf[1]));
}

// Drivers

void test_mg_round_trip() {
    Rig rig({MG});
    rig.can.write_motor_torque_by_name(MotorName::Yaw2, -0.5f);
    rig.can.write();
    const CAN_message_t &command = rig.busses[2].sent.back();
    TEST_ASSERT_EQUAL_HEX32(0x143, command.id);
    TEST_ASSERT_EQUAL_HEX8(0xA1, command.buf[0]);
    const int16_t torque = static_cast<int16_t>(command.buf[5] << 8 | command.buf[4]);
    TEST_ASSERT_LESS_THAN_INT16(0, torque);

    // 180 degrees per second, at the torque commanded
    rig.busses[2].receive(0x143, {0xA1, 25, command.buf[4], command.buf[5], 180, 0});
    rig.can.read();
    const MotorState state = rig.can.get_motor_state_by_name(MotorName::Yaw2);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, PI, state.speed);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.5f, state.torque);
}

void setup() {
    UNITY_BEGIN();
    RUN_TEST(test_init_starts_every_bus_and_gives_up_on_silent_motors);
    RUN_TEST(test_rm_motors_on_a_bus_share_two_frames);
    RUN_TEST(test_feedback_goes_to_the_motor_with_its_id_and_bus);
    RUN_TEST(test_zeroing_the_motors_sends_it);
    RUN_TEST(test_mg_round_trip);
    UNITY_END();
}
