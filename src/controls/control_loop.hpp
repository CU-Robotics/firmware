#pragma once

#include <cstdint>

#include "comms/config_data/robot_config.hpp"
#include "controls/controller_manager.hpp"
#include "controls/estimator_manager.hpp"
#include "controls/reference_governor.hpp"
#include "controls/robot_state_array.hpp"
#include "sensors/can/can_manager.hpp"
#include "sensors/sensor_manager.hpp"
#include "utils/safety_state.hpp"

/// @brief Fraction of a ball past which hold_feeder_position rounds the manual feed target up
constexpr float FEED_ROUND_UP_FRACTION = 0.2f;

/// @brief What the operator is asking of the controls this loop
struct ControlInputs {
    /// @brief Whether targets come from Hive
    bool hive_mode = false;
    /// @brief Whether targets come from the transmitter's sticks
    bool teensy_mode = false;
    /// @brief Whether the mode changed since the last loop
    bool mode_changed = false;
    /// @brief Whether the fast mode switch is on
    bool fast_mode = false;
};

/// @brief What decides whether the motors may be armed, as SafetyState::evaluate takes it
struct SafetyInputs {
    /// @brief Failed preflight checks, a Reason bitmask
    uint16_t pre_flight_flags = 0;
    /// @brief Whether the transmitter's safety switch is engaged
    bool transmitter_safety = false;
    /// @brief Whether Hive has configured the robot
    bool configured = false;
    /// @brief Whether the last main loop overran its time budget
    bool slow_loop = false;
    /// @brief Whether the ref system reports gimbal power is on
    bool gimbal_power = false;
};

/// @brief Turn the chassis onto the 45 degree diagonal nearest the direction it is driving in, by overwriting the
/// target chassis heading velocity
/// @param targets Target states to read the drive direction from and to write the heading velocity to
/// @param chassis_heading Estimated chassis heading position
/// @param engaged Whether fast mode is engaged. Kept by the caller between calls for hysteresis
void apply_fast_mode(RobotStateArray &targets, float chassis_heading, bool &engaged);

/// @brief The robot's control loop: from sensors and targets to motor commands and whether they may be sent.
/// @note This touches no hardware beyond the managers it is given and keeps nothing in globals, so a simulation can run
/// it as the robot does, and several robots at once. Each loop: set the targets, then call update_estimates,
/// update_controls and check_safety, in that order.
class ControlLoop {
  public:
    /// @brief Create the state arrays and the governor
    /// @param state_configs Every state the robot has. Must outlive this object
    explicit ControlLoop(const std::vector<Cfg::State> &state_configs);

    ControlLoop(const ControlLoop &copy) = delete;
    ControlLoop &operator=(const ControlLoop &copy) = delete;

    /// @brief Create the estimators and controllers
    /// @param config Robot config. Must outlive this object
    /// @param sensor_manager Initialized sensors for the estimators to read
    /// @param can_manager Initialized motors to read and command. Must outlive this object
    /// @param ref_data The ref system's data, read every loop. Must outlive this object
    void init(const Cfg::RobotConfig &config, SensorManager &sensor_manager, CANManager &can_manager,
              const RefData &ref_data);

    /// @brief Take every target from Hive
    /// @param states Target states as they arrive in a packet
    void set_hive_targets(const State::Raw states[NUM_STATES]);

    /// @brief Replace the estimated states. The estimators start over from them on the next update_estimates
    /// @param states New estimated states
    void override_estimates(const RobotStateArray &states);

    /// @brief Step the estimators
    void update_estimates();

    /// @brief Govern the targets and step the controllers, leaving a command on each motor
    /// @param inputs What the operator is asking for
    void update_controls(const ControlInputs &inputs);

    /// @brief Decide whether the motors may be armed. If not, zero them and hold the feeder where it is
    /// @param inputs What decides it
    /// @return Whether the motor commands may be sent
    bool check_safety(const SafetyInputs &inputs);

    /// @brief Whether the last check_safety armed the motors
    /// @return true if the motors are armed
    bool motors_armed() const { return m_motors_armed; }

    /// @brief Get what the last check_safety found
    /// @return The safety state, for its reasons
    const SafetyState &safety() const { return m_safety_state; }

    /// @brief Get the target states, to read or to set
    /// @return The target state array
    RobotStateArray &targets() { return m_targets; }
    /// @copydoc targets
    const RobotStateArray &targets() const { return m_targets; }

    /// @brief Get the governed reference states
    /// @return The reference state array
    const RobotStateArray &references() const { return m_references; }

    /// @brief Get the estimated states
    /// @return The estimated state array
    const RobotStateArray &estimates() const { return m_estimates; }

    /// @brief Get the manual feed target, for the transmitter to read and set
    /// @return Balls fed since the start
    float &feed() { return m_feed; }

    /// @brief Get where manual feeding resumes from after a mode change, for the transmitter to read and set
    /// @return Balls fed since the start
    float &last_feed() { return m_last_feed; }

  private:
    /// @brief If the feeder is far behind its target, move the reference to just ahead of where it is
    /// @param inputs What the operator is asking for
    void recover_jammed_feeder(const ControlInputs &inputs);

    /// @brief Hold the feeder reference at its current position so it doesn't spin when re-armed
    void hold_feeder_position();

    /// @brief Estimator manager
    EstimatorManager m_estimator_manager;
    /// @brief Controller manager
    ControllerManager m_controller_manager;
    /// @brief Reference governor
    Governor m_governor;

    /// @brief Estimated states
    RobotStateArray m_estimates;
    /// @brief Governed reference states
    RobotStateArray m_references;
    /// @brief Ungoverned target states
    RobotStateArray m_targets;

    /// @brief What keeps the motors disarmed, if anything
    SafetyState m_safety_state;

    /// @brief Motors to zero while disarmed. Set by init
    CANManager *m_can = nullptr;

    /// @brief Whether the robot has a feeder: the engineer has no shooter
    bool m_has_feeder = false;
    /// @brief Whether the robot has a lower feeder
    bool m_has_lower_feeder = false;

    /// @brief Manual feed target
    float m_feed = 0;
    /// @brief Where manual feeding resumes from after a mode change
    float m_last_feed = 0;

    /// @brief Whether the estimates were overridden since the last update_estimates
    bool m_override_request = false;
    /// @brief Whether update_controls has yet to run
    bool m_is_first_loop = true;
    /// @brief Whether fast mode is engaged
    bool m_fast_mode_engaged = false;
    /// @brief Whether the last check_safety armed the motors
    bool m_motors_armed = false;
};
