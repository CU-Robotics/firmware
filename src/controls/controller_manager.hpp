#pragma once

#include "controller.hpp"
#include "robot_state_array.hpp"
#include "sensors/can/can_manager.hpp"
#include <memory>

/// @brief Manage all controllers
class ControllerManager {
  private:
    /// @brief List of all controllers that are currently active
    std::vector<std::unique_ptr<Controller>> controllers;

    /// @brief List of motors that are available to be used by controllers.
    //  This is used to make sure that two controllers cant write to the same motor
    std::vector<Cfg::MotorName> available_motors;

  public:
    /// @brief assign reference to the can manager
    ControllerManager() {}

    /// @brief Initializes controllers with data from the config yaml
    /// @param controller_configurations read-only config reference storing all config data
    /// @param _can reference to the can data struct
    /// @param state_config reference to the state configuration data
    /// @param ref_data the ref system's data, which controllers read as they step. Must outlive this object
    void init(const std::vector<Cfg::Controller> &controller_configurations, CANManager &_can,
              const std::vector<Cfg::State> &state_config, const RefData &ref_data);

    /// @brief Initializes and adds a new controller to the controller manager
    /// @param controller_config the controller configuration data to use to initialize the controller
    /// @param _can reference to the can data struct to use to initialize the controller
    /// @param state_config reference to the state configuration data
    /// @param ref_data the ref system's data to use to initialize the controller
    void init_controller(const Cfg::Controller &controller_config, CANManager &_can,
                         const std::vector<Cfg::State> &state_config, const RefData &ref_data);

    /// @brief Steps all controllers in the controller manager. This should be called every control loop iteration
    /// @param reference_array the array of reference states that controllers should try to achieve
    /// @param estimate_array the array of estimated states that controllers should use to calculate their outputs
    /// @param target_array the array of target states that controllers should use to calculate their outputs
    /// @param safety_mode_active whether the motors are disarmed, so that controller errors don't count
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array,
              bool safety_mode_active);
};