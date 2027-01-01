#pragma once

#include <map>
#include <memory>
#include <vector>

#include "sensors/can/motor.hpp"

/// @brief Stands in for the CAN manager, whose busses need FlexCAN. It has only the motors a test adds.
class CANManager {
  public:
    /// @brief Count the call
    void zero_all_motors() { zero_calls++; }
    /// @brief Get a motor by name
    /// @return The motor, or nullptr if the test didn't add it
    std::shared_ptr<Motor> get_motor_by_name(Cfg::MotorName name) {
        auto motor = motors.find(name);
        return motor == motors.end() ? nullptr : motor->second;
    }

    /// @brief Motors added by the test
    std::map<Cfg::MotorName, std::shared_ptr<Motor>> motors;

    /// @brief How many times the motors were zeroed
    int zero_calls = 0;
};
