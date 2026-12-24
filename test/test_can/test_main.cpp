#include <Arduino.h>
#include <cstring>
#include <vector>

#include "fake_can_bus.hpp"
#include "sensors/can/SteadywinGIM.hpp"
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
const Cfg::Motor SDC = make_motor(MotorName::Pitch2, MotorControllerType::SDC104, MotorType::GIM6010, 1, 4);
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

void test_gim_torque_stays_under_what_its_driver_accepts() {
    Rig rig({GIM}, true);
    // started, at init
    TEST_ASSERT_EQUAL_HEX32(8, rig.busses[1].sent.back().id);
    TEST_ASSERT_EQUAL_HEX8(0x91, rig.busses[1].sent.back().buf[0]);

    rig.can.write_motor_torque_by_name(MotorName::Pitch1, 0.5f);
    rig.can.write();
    TEST_ASSERT_EQUAL_HEX8(0x93, rig.busses[1].sent.back().buf[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f * GIM3505_MAX_TORQUE, float_at(&rig.busses[1].sent.back().buf[1]));

    rig.can.write_motor_torque_by_name(MotorName::Pitch1, 1.0f);
    rig.can.write();
    TEST_ASSERT_LESS_THAN_FLOAT(GIM3505_RATED_CURRENT * GIM3505_TORQUE_CONSTANT,
                                float_at(&rig.busses[1].sent.back().buf[1]));
}

void test_gim_reply_gives_the_output_position_and_speed() {
    Rig rig({GIM});
    // 3/4 of the position range, middle of the speed and torque ranges
    rig.busses[1].receive(8, {0x93, 0, 30, 0xFF, 0xBF, 0x80, 0x08, 0x00});
    rig.can.read();
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 6.25f, *rig.can.get_motor_by_name(MotorName::Pitch1)->get_position_rad());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, rig.can.get_motor_state_by_name(MotorName::Pitch1).speed);
}

void test_sdc104_waits_for_closed_loop_before_commanding_torque() {
    Rig rig({SDC}, true);
    std::vector<CAN_message_t> &sent = rig.busses[1].sent;
    const auto loop = [&rig] {
        host_fake_micros += 1000;
        rig.can.write_motor_torque_by_name(MotorName::Pitch2, 0.8f);
        rig.can.write();
    };
    const uint32_t id = 4 << 5;
    TEST_ASSERT_EQUAL_HEX32(id | 0x07, sent.back().id);
    TEST_ASSERT_EQUAL_HEX8(1, sent.back().buf[0]); // idle

    loop();
    TEST_ASSERT_EQUAL_HEX32(id | 0x0B, sent.back().id);
    TEST_ASSERT_EQUAL_HEX8(1, sent.back().buf[0]); // torque control
    loop();
    TEST_ASSERT_EQUAL_HEX32(id | 0x07, sent.back().id);
    TEST_ASSERT_EQUAL_HEX8(8, sent.back().buf[0]); // closed loop

    // nothing but zero torque until a heartbeat says it's there
    for (int i = 0; i < 8; i++) {
        loop();
        if ((sent.back().id & 0x1F) == 0x0E) {
            TEST_ASSERT_EQUAL_FLOAT(0.0f, float_at(sent.back().buf));
        }
    }

    rig.busses[1].receive(id | 0x01, {0, 0, 0, 0, 8});
    rig.can.read();
    // then every other frame is the torque, on the motor's side of its 8:1 gearbox, and the rest ask for feedback
    const uint32_t expected[] = {id | 0x0E, id | 0x09, id | 0x0E, id | 0x1C};
    for (int i = 0; i < 8; i++) {
        loop();
        TEST_ASSERT_EQUAL_HEX32(expected[i % 4], sent.back().id);
        if (i % 2 == 0) {
            TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.8f * 11.0f / 8.0f, float_at(sent.back().buf));
        }
    }
}

void test_sdc104_feedback_is_at_the_output() {
    Rig rig({SDC});
    // 2 motor turns, 8 motor turns per second, with an 8:1 gearbox
    rig.busses[1].receive(4 << 5 | 0x09, {0, 0, 0, 0x40, 0, 0, 0, 0x41});
    rig.can.read();
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, PI / 2, *rig.can.get_motor_by_name(MotorName::Pitch2)->get_position_rad());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2 * PI, rig.can.get_motor_state_by_name(MotorName::Pitch2).speed);
}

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
    RUN_TEST(test_gim_torque_stays_under_what_its_driver_accepts);
    RUN_TEST(test_gim_reply_gives_the_output_position_and_speed);
    RUN_TEST(test_sdc104_waits_for_closed_loop_before_commanding_torque);
    RUN_TEST(test_sdc104_feedback_is_at_the_output);
    RUN_TEST(test_mg_round_trip);
    UNITY_END();
}
