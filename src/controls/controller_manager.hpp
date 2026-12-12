#pragma once

#include "controller.hpp"
#include "robot_state_array.hpp"
#include "sensors/can/can_manager.hpp"
#include <memory>
#include <optional>

/// @brief Manage all controllers
class ControllerManager {
  private:
    /// @brief List of all controllers that are currently active
    std::vector<std::unique_ptr<Controller>> controllers;
    /// @brief Non-owning pointer to the active pitch controller, if configured.
    PitchController *pitch_controller = nullptr;
    /// @brief Non-owning pointer to the active X-drive controller, if configured.
    XDriveController *xdrive_controller = nullptr;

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
    void init(const std::vector<Cfg::Controller> &controller_configurations, CANManager &_can,
              const std::vector<Cfg::State> &state_config);

    /// @brief Initializes and adds a new controller to the controller manager
    /// @param controller_config the controller configuration data to use to initialize the controller
    /// @param _can reference to the can data struct to use to initialize the controller
    /// @param state_config reference to the state configuration data
    void init_controller(const Cfg::Controller &controller_config, CANManager &_can,
                         const std::vector<Cfg::State> &state_config);

    /// @brief Clear pitch and XY velocity integrators on mode changes or when motors are disarmed.
    void reset_motion_integrators();

#ifdef DEBUG
    /// @brief Read the active pitch position integral gain.
    /// @return Current gain, or nullopt if no pitch controller is configured.
    std::optional<float> pitch_position_i_gain() const;

    /// @brief Change the active pitch position integral gain.
    /// @param gain New position-loop integral gain.
    /// @return Whether a pitch controller is configured.
    bool set_pitch_position_i_gain(float gain);

    /// @brief Read the XY velocity integral gain and per-axis contributions.
    /// @return Snapshot, or nullopt if no X-drive controller is configured.
    std::optional<XDriveController::XYVelocityIntegral> xy_velocity_integral() const;

    /// @brief Change the active XY velocity integral gain.
    /// @param gain Shared gain for X and Y.
    /// @return Whether an X-drive controller is configured.
    bool set_xy_velocity_i_gain(float gain);
#endif

    /// @brief Steps all controllers in the controller manager. This should be called every control loop iteration
    /// @param reference_array the array of reference states that controllers should try to achieve
    /// @param estimate_array the array of estimated states that controllers should use to calculate their outputs
    /// @param target_array the array of target states that controllers should use to calculate their outputs
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array);
};