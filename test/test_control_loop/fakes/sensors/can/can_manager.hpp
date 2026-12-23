#pragma once

#include <memory>
#include <vector>

#include "sensors/can/motor.hpp"

/// @brief Stands in for the CAN manager, whose busses need FlexCAN. It has no motors.
class CANManager {
  public:
    /// @brief Count the call
    void zero_all_motors() { zero_calls++; }
    /// @brief There are no motors
    /// @return nullptr
    std::shared_ptr<Motor> get_motor_by_name(Cfg::MotorName) { return nullptr; }

    /// @brief How many times the motors were zeroed
    int zero_calls = 0;
};
