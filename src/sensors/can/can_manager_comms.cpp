// apart from can_manager.cpp so that one needs no comms layer, and so no Ethernet or HID, to build
#include "can_manager.hpp"
#include "comms/data/motor_state_data.hpp"
#include "comms/data/sendable.hpp"

void CANManager::send_to_comms() const {
    for (const auto &[name, motor] : m_motor_name_map) {
        Comms::Sendable<MotorStateData> motor_state_sendable;
        MotorState state = motor->get_state();
        motor_state_sendable.data.motor_name = name;
        motor_state_sendable.data.torque = state.torque;
        motor_state_sendable.data.commanded_torque = motor->get_commanded_motor_torque();
        motor_state_sendable.data.speed = state.speed;
        motor_state_sendable.data.position = state.position;
        motor_state_sendable.data.temperature = state.temperature;

        motor_state_sendable.send_to_comms();
    }
}
