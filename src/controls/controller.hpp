#pragma once

#include <array>

/// @brief Shared controller calculations, also available to host unit tests.
namespace controller {
/// @brief X-drive motor velocity targets in controller motor index order [0, 1, 2, 3].
/// @details Values retain the input velocity units and are not clamped or normalized.
using MotorVelocities = std::array<float, 4>;

/// @brief Compute the motor output scale from the available power buffer.
/// @param buffer Current power buffer level.
/// @param limit_thresh Buffer level below which limiting starts, in the same units as buffer.
/// @param critical_thresh Buffer offset used in the limiting calculation, in the same units as buffer.
/// @return If buffer is below limit_thresh, (buffer - critical_thresh) / limit_thresh
/// clamped to [0, 1]; otherwise, 1.
float compute_power_limit_ratio(float buffer, float limit_thresh, float critical_thresh);

/// @brief Mix translation and rotation into four X-drive motor velocity targets.
/// @param x Translational velocity input along the reference frame's x axis.
/// @param y Translational velocity input along the reference frame's y axis.
/// @param rot Rotational contribution added to each motor target, in the same units as x and y.
/// @param heading Chassis heading relative to the translation reference frame, in radians.
/// @return Unclamped, unnormalized motor velocity targets in controller motor index order [0, 1, 2, 3].
MotorVelocities xdrive_mix(float x, float y, float rot, float heading);

/// @brief Keep the claw's motor within its grip torque, whichever way it pushes.
/// @param output Normalized motor torque the claw's loops ask for.
/// @param grip Most normalized torque it may have. Below 0 counts as 0, and above 1 as 1.
/// @return The output, no further from 0 than grip.
float limit_grip(float output, float grip);
} // namespace controller

// Host tests exercise the calculations without Teensy hardware dependencies.
#ifndef UNIT_TEST
#include "arm_linkage.hpp"
#include "estimator.hpp"
#include "filters/pid_filter.hpp"
#include "sensors/can/motor.hpp"
#include "utils/safety.hpp"
#include "utils/system_log.hpp"
#include "utils/timing.hpp"

#include "comms/config_data/controller.hpp"
#include "reference_governor.hpp"
#include "robot_state_array.hpp"
#include "sensors/RefSystemPacketDefs.hpp"
#include "sensors/can/can_manager.hpp"
#include <cmath>
#include <memory>
#include <optional>

/// @brief Parent controller struct, all controllers should be based off of this.
struct Controller {
  protected:
    /// @brief config data for this specific controller
    const Cfg::Controller &controller_config;

    /// @brief Timer object so we can use dt in controllers
    Timer timer;

    /// @brief Whether the motors are disarmed. The robot isn't being controlled then, so errors don't count
    bool safety_mode_active = false;

    /// @brief Internal tracking for controller error exceedance on a single state.
    struct ErrorMonitor {
        /// @brief Whether the error monitor has been initialized with an initial error value
        bool initialized = false;
        /// @brief Whether the error is currently exceeding the configured limit
        bool exceeding = false;
        /// @brief The previous control loop error value, used for unwrapping wrapped errors
        float previous_error = 0.0f;
        /// @brief Timestamp in microseconds when the error first exceeded the limit
        uint32_t exceed_start_us = 0;
    };

  public:
    /// @brief Construct the controller and get the config data
    /// @param _controller_config config data for this controller
    Controller(const Cfg::Controller &_controller_config) : controller_config(_controller_config) {};

    /// @brief Virtual destructor since this is a parent class
    virtual ~Controller() {};

    /// @brief sends motor commands based on a reference and estimated state
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    /// @param target_array current target robot state array
    virtual void step(RobotStateArray &reference_array, RobotStateArray &estimate_array,
                      RobotStateArray &target_array) = 0;

    /// @brief Validate controller state before stepping.
    /// Managers call this so controller-specific checks live outside the control loop itself.
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    virtual void validate(const RobotStateArray &reference_array, const RobotStateArray &estimate_array) {}

    /// @brief Tell the controller whether the motors are disarmed. Managers call this before validate.
    /// @param active whether safety mode is active
    void set_safety_mode(bool active) { safety_mode_active = active; }

    /// @brief Resets integrators/timers
    virtual void reset() { timer.start(); }
    /// @brief Get the controller configuration data
    /// @return const reference to the controller config struct for this controller
    const Cfg::Controller &config() const { return controller_config; }

  protected:
    /// @brief Handle a controller-specific error event after the shared exceedance check has decided to escalate.
    /// Default behavior is to call the global safety procedure; controllers may override to implement custom handling.
    /// @param controller_name Name of the controller for diagnostics.
    /// @param state_name Name of the controlled state for diagnostics.
    /// @param reference_state Target state.
    /// @param estimate_state Estimated state.
    /// @param error The signed controller error that triggered the escalation.
    virtual void handleControllerError(const char *controller_name, const char *state_name,
                                       const State &reference_state, const State &estimate_state, float error);

    /// @brief Get the state value used for controller error checks based on the state governor type.
    /// @param state The state to inspect.
    /// @return The state value corresponding to the configured governor type.
    static float get_state_error_value(const State &state) {
        switch (state.config().governor_type) {
        case Cfg::StateOrder::Position:
            return state.get_position();
        case Cfg::StateOrder::Velocity:
            return state.get_velocity();
        case Cfg::StateOrder::Acceleration:
            return state.get_acceleration();
        default:
            return state.get_position();
        }
    }

    /// @brief Check a single state pair for error exceedance and dispatch to the controller-specific error handler if
    /// the exceedance persists too long.
    /// @param controller_name Name of the controller for diagnostics.
    /// @param state_name Name of the controlled state for diagnostics.
    /// @param reference_state Target state.
    /// @param estimate_state Estimated state.
    /// @param monitor Persistent monitoring state for this controlled state.
    void checkControllerError(const char *controller_name, const char *state_name, const State &reference_state,
                              const State &estimate_state, ErrorMonitor &monitor);

    /// @brief Helper function to get a motor by its generic use. Will trigger safety procedure if the motor is not
    /// available.
    /// @param use the generic use of the motor to get
    /// @param can reference to the CAN manager to get motor objects so we can write directly to motors
    /// @param available_motors list of motor names that are available to be used; this is to prevent multiple
    /// controllers from trying to control the same motor
    /// @return shared pointer to the motor object that corresponds to the generic use requested
    std::shared_ptr<Motor> get_motor_by_generic_use(Cfg::GenericControllerMotorUse use, CANManager &can,
                                                    std::vector<Cfg::MotorName> &available_motors) const {
        Cfg::MotorName requested_motor_name = controller_config.get_motor_name_by_generic_use(use);
        for (const auto &motor_name : available_motors) {
            if (motor_name == requested_motor_name) {
                return can.get_motor_by_name(requested_motor_name);
            }
        }
        safety::safety_procedure("Controller requires motor that is not available. (multiple controllers may be trying "
                                 "to use the same motor)",
                                 safety::errorSeverity::Error);
        return can.get_motor_by_name(requested_motor_name);
    }
};

/// @brief Position controller for the chassis
struct XDriveController : public Controller {
  private:
    /// @brief control chassis position in x and y axis
    Cfg::SubController xy_position_controller;
    /// @brief control chassis velocity in x and y axis
    Cfg::SubController xy_velocity_controller;
    /// @brief control chassis angle
    Cfg::SubController chassis_angle_controller;
    /// @brief control chassis angular velocity
    Cfg::SubController chassis_angular_velocity_controller;
    /// @brief control the actual motor velocities based on the outputs of the higher level controllers
    Cfg::SubController low_level_velocity_controller;
    /// @brief control input to motors based on ref power buffer so we don't draw too much.
    Cfg::SubController power_buffer_controller;

    /// @brief filter for calculating pid position controller outputs. 3 for x, y, and chassis angle
    PIDFilter pidp[3];
    /// @brief filter for calculating pid velocity controller outputs. 3 for x, y, and chassis angle
    PIDFilter pidv[3];
    /// @brief outputs of the pid position controller
    float outputp[4];
    /// @brief outputs of the pid velocity controller
    float outputv[4];
    /// @brief combined outputs of the pid position and velocity controllers
    float output[4];
    /// @brief target motor velocity
    controller::MotorVelocities motor_velocity;

    /// @brief front left chassis motor
    std::shared_ptr<Motor> chassis_motor_1; // front left
    /// @brief front right chassis motor
    std::shared_ptr<Motor> chassis_motor_2; // front right
    /// @brief back right chassis motor
    std::shared_ptr<Motor> chassis_motor_3; // back right
    /// @brief back left chassis motor
    std::shared_ptr<Motor> chassis_motor_4; // back left

    /// @brief state name for the chassis x axis
    const Cfg::StateName &chassis_x_state;
    /// @brief state name for the chassis y axis
    const Cfg::StateName &chassis_y_state;
    /// @brief state name for the chassis yaw axis
    const Cfg::StateName &chassis_heading_state;

    /// @brief the ref system's data, for the power buffer
    const RefData &ref_data;

    /// @brief error tracking for the chassis x axis
    ErrorMonitor chassis_x_error_monitor;
    /// @brief error tracking for the chassis y axis
    ErrorMonitor chassis_y_error_monitor;
    /// @brief error tracking for the chassis heading axis
    ErrorMonitor chassis_heading_error_monitor;

  public:
    /// @brief Construct the controller and get the subcontroller configs and motor objects from the config data
    /// @param controller_config config data for this controller
    /// @param can reference to the CAN manager to get motor objects so we can write directly to motors
    /// @param available_motors list of motor names that are available to be used; this is to prevent multiple
    /// controllers from trying to control the same motor
    /// @param ref_data the ref system's data, to read the power buffer from. Must outlive this object
    XDriveController(const Cfg::Controller &controller_config, CANManager &can,
                     std::vector<Cfg::MotorName> &available_motors, const RefData &ref_data)
        : Controller(controller_config),
          chassis_x_state{controller_config.get_state_name_by_generic_use(Cfg::GenericControllerStateUse::ChassisX)},
          chassis_y_state(controller_config.get_state_name_by_generic_use(Cfg::GenericControllerStateUse::ChassisY)),
          chassis_heading_state(
              controller_config.get_state_name_by_generic_use(Cfg::GenericControllerStateUse::ChassisHeading)),
          ref_data(ref_data) {

        xy_position_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::XYPositionController);
        xy_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::XYVelocityController);
        chassis_angle_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::ChassisAngleController);
        chassis_angular_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::ChassisAngularVelocityController);
        low_level_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::LowLevelVelocityController);
        power_buffer_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::PowerBufferController);

        chassis_motor_1 =
            get_motor_by_generic_use(Cfg::GenericControllerMotorUse::ChassisFrontRight, can, available_motors);
        chassis_motor_2 =
            get_motor_by_generic_use(Cfg::GenericControllerMotorUse::ChassisBackRight, can, available_motors);
        chassis_motor_3 =
            get_motor_by_generic_use(Cfg::GenericControllerMotorUse::ChassisBackLeft, can, available_motors);
        chassis_motor_4 =
            get_motor_by_generic_use(Cfg::GenericControllerMotorUse::ChassisFrontLeft, can, available_motors);
    }

    /// @brief sends motor commands based on a reference and estimated state
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    /// @param target_array current target robot state array
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array);

    /// @copydoc Controller::validate
    void validate(const RobotStateArray &reference_array, const RobotStateArray &estimate_array) override;

    /// @brief Handle a chassis controller error.
    /// @param controller_name Name of the controller for diagnostics.
    /// @param state_name Name of the controlled state for diagnostics.
    /// @param reference_state Target state.
    /// @param estimate_state Estimated state.
    /// @param error The signed controller error that triggered the escalation.
    void handleControllerError(const char *controller_name, const char *state_name, const State &reference_state,
                               const State &estimate_state, float error) override;

    /// @brief reset the controller
    inline void reset() {
        Controller::reset();
        for (int i = 0; i < 3; i++) {
            pidp[i].sumError = 0.0;
            pidv[i].sumError = 0.0;
        }
        chassis_x_error_monitor = ErrorMonitor{};
        chassis_y_error_monitor = ErrorMonitor{};
        chassis_heading_error_monitor = ErrorMonitor{};
    }
};

/// @brief Controller for the yaw
struct YawController : public Controller {
  private:
    /// @brief control yaw position
    Cfg::SubController full_state_position_controller;
    /// @brief control yaw velocity
    Cfg::SubController full_state_velocity_controller;

    /// @brief filter for calculating pid position controller outputs
    PIDFilter pidp;
    /// @brief filter for calculating pid velocity controller outputs
    PIDFilter pidv;
    /// @brief yaw motor 1
    std::shared_ptr<Motor> yaw_motor_1;
    /// @brief yaw motor 2
    std::shared_ptr<Motor> yaw_motor_2;
    /// @brief state name for the yaw axis
    const Cfg::StateName &yaw_angle_state;

    /// @brief error tracking for the yaw axis
    ErrorMonitor yaw_error_monitor;

  public:
    /// @brief Construct the controller and get the subcontroller configs and motor objects from the config data
    /// @param controller_config config data for this controller
    /// @param can reference to the CAN manager to get motor objects so we can write directly
    /// @param available_motors list of motor names that are available to be used; this is to prevent multiple
    /// controllers from trying to control the same motor
    YawController(const Cfg::Controller &controller_config, CANManager &can,
                  std::vector<Cfg::MotorName> &available_motors)
        : Controller(controller_config),
          yaw_angle_state(controller_config.get_state_name_by_generic_use(Cfg::GenericControllerStateUse::GimbalYaw)) {
        full_state_position_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStatePositionController);
        full_state_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStateVelocityController);

        yaw_motor_1 = get_motor_by_generic_use(Cfg::GenericControllerMotorUse::Yaw1, can, available_motors);
        yaw_motor_2 = get_motor_by_generic_use(Cfg::GenericControllerMotorUse::Yaw2, can, available_motors);
    }

    /// @brief sends motor commands based on a reference and estimated state
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    /// @param target_array current target robot state array
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array);

    /// @copydoc Controller::validate
    void validate(const RobotStateArray &reference_array, const RobotStateArray &estimate_array) override;

    /// @brief Handle a yaw controller error.
    /// @param controller_name Name of the controller for diagnostics.
    /// @param state_name Name of the controlled state for diagnostics.
    /// @param reference_state Target state.
    /// @param estimate_state Estimated state.
    /// @param error The signed controller error that triggered the escalation.
    void handleControllerError(const char *controller_name, const char *state_name, const State &reference_state,
                               const State &estimate_state, float error) override;

    /// @brief reset the controller
    inline void reset() {
        Controller::reset();
        pidp.sumError = 0.0;
        pidv.sumError = 0.0;
        yaw_error_monitor = ErrorMonitor{};
    }
};
/// @brief Controller for the pitch
struct PitchController : public Controller {

  private:
    /// @brief control position in the pitch axis
    Cfg::SubController full_state_position_controller;
    /// @brief control velocity in the pitch axis
    Cfg::SubController full_state_velocity_controller;
    /// @brief filter for calculating pid position controller outputs
    PIDFilter pidp;
    /// @brief filter for calculating pid velocity controller outputs
    PIDFilter pidv;
    /// @brief pitch motor 1
    std::shared_ptr<Motor> pitch_motor_1;
    /// @brief pitch motor 2
    std::shared_ptr<Motor> pitch_motor_2;
    /// @brief state name for the pitch axis
    const Cfg::StateName &pitch_angle_state;

    /// @brief error tracking for the pitch axis
    ErrorMonitor pitch_error_monitor;

  public:
    /// @brief Construct the controller and get the subcontroller configs and motor objects from the config data
    /// @param controller_config config data for this controller
    /// @param can reference to the CAN manager to get motor objects so we can write directly to motors
    /// @param available_motors list of motor names that are available to be used; this is to prevent multiple
    /// controllers from trying to control the same motor
    PitchController(const Cfg::Controller &controller_config, CANManager &can,
                    std::vector<Cfg::MotorName> &available_motors)
        : Controller(controller_config), pitch_angle_state(controller_config.get_state_name_by_generic_use(
                                             Cfg::GenericControllerStateUse::GimbalPitch)) {
        full_state_position_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStatePositionController);
        full_state_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStateVelocityController);

        pitch_motor_1 = get_motor_by_generic_use(Cfg::GenericControllerMotorUse::PitchLeft, can, available_motors);
        pitch_motor_2 = get_motor_by_generic_use(Cfg::GenericControllerMotorUse::PitchRight, can, available_motors);
    }

    /// @brief sends motor commands based on a reference and estimated state
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    /// @param target_array current target robot state array
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array);

    /// @copydoc Controller::validate
    void validate(const RobotStateArray &reference_array, const RobotStateArray &estimate_array) override;

    /// @brief Handle a pitch controller error.
    /// @param controller_name Name of the controller for diagnostics.
    /// @param state_name Name of the controlled state for diagnostics.
    /// @param reference_state Target state.
    /// @param estimate_state Estimated state.
    /// @param error The signed controller error that triggered the escalation.
    void handleControllerError(const char *controller_name, const char *state_name, const State &reference_state,
                               const State &estimate_state, float error) override;

    /// @brief reset the controller
    inline void reset() {
        Controller::reset();
        pidp.sumError = 0.0;
        pidv.sumError = 0.0;
        pitch_error_monitor = ErrorMonitor{};
    }
};

/// @brief Controller for the flywheels
struct FlywheelController : public Controller {
  private:
    /// @brief control velocity of the balls launched by the flywheels
    Cfg::SubController high_level_velocity_controller;
    /// @brief control the actual motor velocities based on the outputs of the higher level controller
    Cfg::SubController low_level_velocity_controller;

    /// @brief filter for controlling meters/second
    PIDFilter pid_high;
    /// @brief filter for controlling motor velocity
    PIDFilter pid_low;

    /// @brief flywheel motor 1
    std::shared_ptr<Motor> flywheel_motor_1;
    /// @brief flywheel motor 2
    std::shared_ptr<Motor> flywheel_motor_2;
    /// @brief flywheel motor 3 (if it exists, otherwise nullptr)
    std::shared_ptr<Motor> flywheel_motor_3;

    /// @brief number of flywheel motors (2 or 3 depending on config)
    int num_flywheel_motors;

    /// @brief the directions of the flywheel motors, stored in an array for easy access in the control loop
    int flywheel_directions[3];

    /// @brief state name for the flywheel velocity
    const Cfg::StateName &flywheel_velocity_state;

    /// @brief error tracking for the flywheel state
    ErrorMonitor flywheel_error_monitor;

  public:
    /// @brief Construct the controller and get the subcontroller configs and motor objects from the config data
    /// @param controller_config config data for this controller
    /// @param can reference to the CAN manager to get motor objects so we can write directly
    /// @param available_motors list of motor names that are available to be used; this is to prevent multiple
    /// controllers from trying to control the same motor
    FlywheelController(const Cfg::Controller &controller_config, CANManager &can,
                       std::vector<Cfg::MotorName> &available_motors)
        : Controller(controller_config), flywheel_velocity_state(controller_config.get_state_name_by_generic_use(
                                             Cfg::GenericControllerStateUse::ShooterBallVelocity)) {
        high_level_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::HighLevelVelocityController);
        low_level_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::LowLevelVelocityController);

        flywheel_motor_1 =
            get_motor_by_generic_use(Cfg::GenericControllerMotorUse::FlywheelLeft, can, available_motors);
        flywheel_motor_2 =
            get_motor_by_generic_use(Cfg::GenericControllerMotorUse::FlywheelRight, can, available_motors);
        if (controller_config.gear_ratios.motor3_direction !=
            0) { // if a third flywheel motor is specified, get it. Otherwise leave as nullptr and skip in control loop
            flywheel_motor_3 =
                get_motor_by_generic_use(Cfg::GenericControllerMotorUse::FlywheelBottom, can, available_motors);
            num_flywheel_motors = 3;
        } else {
            flywheel_motor_3 = nullptr;
            num_flywheel_motors = 2;
        }
        flywheel_directions[0] = controller_config.gear_ratios.motor1_direction;
        flywheel_directions[1] = controller_config.gear_ratios.motor2_direction;
        flywheel_directions[2] = controller_config.gear_ratios.motor3_direction;
    }

    /// @brief sends motor commands based on a reference and estimated state
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    /// @param target_array current target robot state array
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array);

    /// @copydoc Controller::validate
    void validate(const RobotStateArray &reference_array, const RobotStateArray &estimate_array) override;

    /// @brief Handle a flywheel controller error.
    /// @param controller_name Name of the controller for diagnostics.
    /// @param state_name Name of the controlled state for diagnostics.
    /// @param reference_state Target state.
    /// @param estimate_state Estimated state.
    /// @param error The signed controller error that triggered the escalation.
    void handleControllerError(const char *controller_name, const char *state_name, const State &reference_state,
                               const State &estimate_state, float error) override;

    /// @brief reset the controller
    inline void reset() {
        Controller::reset();
        pid_high.sumError = 0.0;
        pid_low.sumError = 0.0;
        flywheel_error_monitor = ErrorMonitor{};
    }
};

/// @brief Controller for the ball feeder
struct FeederController : public Controller {
  private:
    /// @brief control position of the feeder
    Cfg::SubController full_state_position_controller;
    /// @brief control velocity of the feeder
    Cfg::SubController full_state_velocity_controller;
    /// @brief filter for calculating pid position controller outputs
    PIDFilter pidp;
    /// @brief filter for calculating pid velocity controller outputs
    PIDFilter pidv;
    /// @brief motor attached to the feeder
    std::shared_ptr<Motor> feeder_motor;
    /// @brief state name for the feeder position
    const Cfg::StateName &feeder_position_state;

    /// @brief error tracking for the feeder state
    ErrorMonitor feeder_error_monitor;

  public:
    /// @brief Construct the controller and get the subcontroller configs and motor objects from the config data
    /// @param controller_config config data for this controller
    /// @param can reference to the CAN manager to get motor objects so we can write directly to motors
    /// @param available_motors list of motor names that are available to be used; this is to prevent multiple
    /// controllers from trying to control the same motor
    FeederController(const Cfg::Controller &controller_config, CANManager &can,
                     std::vector<Cfg::MotorName> &available_motors)
        : Controller(controller_config), feeder_position_state(controller_config.get_state_name_by_generic_use(
                                             Cfg::GenericControllerStateUse::FeederBallPosition)) {
        full_state_position_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStatePositionController);
        full_state_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStateVelocityController);

        feeder_motor = get_motor_by_generic_use(Cfg::GenericControllerMotorUse::Feeder, can, available_motors);
    }

    /// @brief sends motor commands based on a reference and estimated state
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    /// @param target_array current target robot state array
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array);

    /// @copydoc Controller::validate
    void validate(const RobotStateArray &reference_array, const RobotStateArray &estimate_array) override;

    /// @brief Handle a feeder controller error.
    /// @param controller_name Name of the controller for diagnostics.
    /// @param state_name Name of the controlled state for diagnostics.
    /// @param reference_state Target state.
    /// @param estimate_state Estimated state.
    /// @param error The signed controller error that triggered the escalation.
    void handleControllerError(const char *controller_name, const char *state_name, const State &reference_state,
                               const State &estimate_state, float error) override;

    /// @brief reset the controller
    inline void reset() {
        Controller::reset();
        pidp.sumError = 0.0;
        pidv.sumError = 0.0;
        feeder_error_monitor = ErrorMonitor{};
    }
};

/// @brief Controller for the lower ball feeder on bottom fed
struct LowerFeederController : public Controller {
  private:
    /// @brief control position of the upper feeder
    Cfg::SubController upper_position_controller;
    /// @brief control velocity of the upper feeder
    Cfg::SubController upper_velocity_controller;
    /// @brief control position of the lower feeder
    Cfg::SubController lower_position_controller;
    /// @brief control velocity of the lower feeder
    Cfg::SubController lower_velocity_controller;
    /// @brief filter for calculating pid position controller outputs
    PIDFilter upper_pidp;
    /// @brief filter for calculating pid velocity controller outputs
    PIDFilter upper_pidv;
    /// @brief filter for calculating pid position controller outputs
    PIDFilter lower_pidp;
    /// @brief filter for calculating pid velocity controller outputs
    PIDFilter lower_pidv;
    /// @brief motor attached to the feeder
    std::shared_ptr<Motor> near_feeder_motor;
    /// @brief motor attached to the feeder
    std::shared_ptr<Motor> far_feeder_motor;
    /// @brief motor attached to the upper feeder
    std::shared_ptr<Motor> upper_feeder_motor;
    /// @brief state name for the upper feeder position
    const Cfg::StateName &upper_feeder_position_state;
    /// @brief state name for the lower feeder position
    const Cfg::StateName &lower_feeder_position_state;

    /// @brief error tracking for the lower feeder state
    ErrorMonitor lower_feeder_error_monitor;

    /// @brief A reference kept internal to the controller which can update the upper feeder position independently of
    /// the main reference array.
    RobotStateArray upper_feeder_reference_state;
    /// @brief Governor for the upper feeder reference state
    Governor upper_feeder_reference_governor;
    /// @brief for internally tracking the target position of the upper feeder
    RobotStateArray upper_target;

    /// @brief timer for measuring feeder delay in the controls side
    float target_increase_time = 0.0;
    /// @brief used for tracking whether the feeder delay timer is active
    bool timer_active = false;

  public:
    /// @brief Construct the controller and get the subcontroller configs and motor objects from the config data
    /// @param controller_config config data for this controller
    /// @param can reference to the CAN manager to get motor objects so we can write directly to motors
    /// @param available_motors list of motor names that are available to be used; this is to prevent multiple
    /// controllers from trying to control the same motor
    /// @param state_config list of all state configs so we can find governor limits for the upper feeder reference
    /// state
    LowerFeederController(const Cfg::Controller &controller_config, CANManager &can,
                          std::vector<Cfg::MotorName> &available_motors, const std::vector<Cfg::State> &state_config)
        : Controller(controller_config), upper_feeder_position_state(controller_config.get_state_name_by_generic_use(
                                             Cfg::GenericControllerStateUse::UpperFeederBallPosition)),
          lower_feeder_position_state(
              controller_config.get_state_name_by_generic_use(Cfg::GenericControllerStateUse::LowerFeederBallPosition)),
          upper_feeder_reference_state({}), upper_feeder_reference_governor({}), upper_target({}) {
        lower_position_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::LowerFeederPositionController);
        lower_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::LowerFeederVelocityController);
        upper_position_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::UpperFeederPositionController);
        upper_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::UpperFeederVelocityController);

        near_feeder_motor = get_motor_by_generic_use(Cfg::GenericControllerMotorUse::NearFeeder, can, available_motors);
        far_feeder_motor = get_motor_by_generic_use(Cfg::GenericControllerMotorUse::FarFeeder, can, available_motors);
        upper_feeder_motor =
            get_motor_by_generic_use(Cfg::GenericControllerMotorUse::UpperFeeder, can, available_motors);

        bool found = false;
        for (auto &state : state_config) {
            if (state.name == upper_feeder_position_state) {
                SystemLog.info(Subsystem::Controls, "state config, reference limits velocity: min %f, max %f\n",
                               state.reference_limits.velocity.min, state.reference_limits.velocity.max);
                upper_feeder_reference_state.set_state(state);
                upper_target.set_state(state);
                upper_feeder_reference_governor.set_state(state);
                upper_feeder_reference_governor.set_reference_array(upper_feeder_reference_state);
                found = true;
            }
        }
        if (!found) {
            safety::safety_procedure("Upper Feeder state config not found in config", safety::errorSeverity::Error);
        }
    }

    /// @brief sends motor commands based on a reference and estimated state
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    /// @param target_array current target robot state array
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array);

    /// @copydoc Controller::validate
    void validate(const RobotStateArray &reference_array, const RobotStateArray &estimate_array) override;

    /// @brief reset the controller
    inline void reset() {
        Controller::reset();
        upper_pidp.sumError = 0.0;
        upper_pidv.sumError = 0.0;
        lower_pidp.sumError = 0.0;
        lower_pidv.sumError = 0.0;
        lower_feeder_error_monitor = ErrorMonitor{};
    }
};

/// @brief Controller for a single engineer arm joint driven by one motor
struct ArmJointController : public Controller {
  private:
    /// @brief control position of the joint
    Cfg::SubController full_state_position_controller;
    /// @brief control velocity of the joint
    Cfg::SubController full_state_velocity_controller;
    /// @brief filter for calculating pid position controller outputs
    PIDFilter pidp;
    /// @brief filter for calculating pid velocity controller outputs
    PIDFilter pidv;
    /// @brief motor driving the joint
    std::shared_ptr<Motor> joint_motor;
    /// @brief state name for the joint
    const Cfg::StateName &joint_state;
    /// @brief the linkage whose crank the motor turns; null if it drives the joint directly
    const ArmLinkage *linkage;

    /// @brief error tracking for the joint
    ErrorMonitor joint_error_monitor;

    /// @brief What holds the joint up against gravity where the arm is now. The position controller's f gain says how
    /// much of it to use.
    /// @param estimate_array current estimate robot state array. An arm joint with no estimate counts as at 0
    /// @return Joint torque, or force, in full scales of its motor's torque: before any linkage's ratio. 0 if this
    /// isn't one of the arm's joints
    float holding_torque(RobotStateArray &estimate_array) const;

  public:
    /// @brief Construct the controller and get the subcontroller configs and motor objects from the config data
    /// @param controller_config config data for this controller
    /// @param can reference to the CAN manager to get motor objects so we can write directly to motors
    /// @param available_motors list of motor names that are available to be used; this is to prevent multiple
    /// controllers from trying to control the same motor
    /// @param linkage the linkage whose crank the motor turns, or null if it drives the joint directly
    ArmJointController(const Cfg::Controller &controller_config, CANManager &can,
                       std::vector<Cfg::MotorName> &available_motors, const ArmLinkage *linkage)
        : Controller(controller_config),
          joint_state(controller_config.get_state_name_by_generic_use(Cfg::GenericControllerStateUse::ArmJoint)),
          linkage(linkage) {
        full_state_position_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStatePositionController);
        full_state_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStateVelocityController);

        joint_motor = get_motor_by_generic_use(Cfg::GenericControllerMotorUse::ArmJoint, can, available_motors);
    }

    /// @brief sends motor commands based on a reference and estimated state
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    /// @param target_array current target robot state array
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array);

    /// @copydoc Controller::validate
    void validate(const RobotStateArray &reference_array, const RobotStateArray &estimate_array) override;

    /// @brief reset the controller
    inline void reset() {
        Controller::reset();
        pidp.sumError = 0.0;
        pidv.sumError = 0.0;
        joint_error_monitor = ErrorMonitor{};
    }
};

/// @brief Controller for the claw on the end of the engineer's arm, opened and closed by one motor.
/// @details The state is the gap between the jaws. To pick something up, ask for a gap smaller than it is: the jaws
/// stop on it and the position loop pushes on, up to the grip torque. To let go, ask for a bigger one. So unlike a
/// joint, the claw is meant to sit short of its reference: that isn't an error, and there is no validate() to call it
/// one.
struct ClawController : public Controller {
  private:
    /// @brief control the gap between the jaws
    Cfg::SubController full_state_position_controller;
    /// @brief control how fast the gap changes
    Cfg::SubController full_state_velocity_controller;
    /// @brief how hard the claw may squeeze
    Cfg::SubController claw_grip_controller;
    /// @brief filter for calculating pid position controller outputs
    PIDFilter pidp;
    /// @brief filter for calculating pid velocity controller outputs
    PIDFilter pidv;
    /// @brief motor driving both jaws
    std::shared_ptr<Motor> claw_motor;
    /// @brief state name for the claw
    const Cfg::StateName &claw_state;

  public:
    /// @brief Construct the controller and get the subcontroller configs and motor objects from the config data
    /// @param controller_config config data for this controller
    /// @param can reference to the CAN manager to get motor objects so we can write directly to motors
    /// @param available_motors list of motor names that are available to be used; this is to prevent multiple
    /// controllers from trying to control the same motor
    ClawController(const Cfg::Controller &controller_config, CANManager &can,
                   std::vector<Cfg::MotorName> &available_motors)
        : Controller(controller_config),
          claw_state(controller_config.get_state_name_by_generic_use(Cfg::GenericControllerStateUse::ArmJoint)) {
        full_state_position_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStatePositionController);
        full_state_velocity_controller =
            controller_config.get_sub_controller_by_type(Cfg::SubControllerType::FullStateVelocityController);
        claw_grip_controller = controller_config.get_sub_controller_by_type(Cfg::SubControllerType::ClawGripController);

        claw_motor = get_motor_by_generic_use(Cfg::GenericControllerMotorUse::ArmJoint, can, available_motors);
    }

    /// @brief sends motor commands based on a reference and estimated state
    /// @param reference_array current target robot state array
    /// @param estimate_array current estimate robot state array
    /// @param target_array current target robot state array
    void step(RobotStateArray &reference_array, RobotStateArray &estimate_array, RobotStateArray &target_array);

    /// @brief reset the controller
    inline void reset() {
        Controller::reset();
        pidp.sumError = 0.0;
        pidv.sumError = 0.0;
    }
};

#endif // UNIT_TEST
