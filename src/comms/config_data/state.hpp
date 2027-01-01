#pragma once
#include "comms/data/comms_data.hpp" // for CommsData, TypeLabel,
#include <stdint.h>

namespace Cfg {
/// @brief StateName is a unique identifier for every possible robot state that we want to estimate and control.
enum class StateName : uint32_t {
    UnsetStateName,
    ChassisX,
    ChassisY,
    ChassisHeading,
    GimbalYaw,
    GimbalPitch,
    Flywheels,
    Feeder,
    LowerFeeder,
    /// The engineer arm's first pitch joint, which raises the whole arm, in radians.
    /// 0 is the arm level, and negative raises it.
    ArmPitch1,
    /// How far the engineer arm's slide is extended, in meters. 0 is fully retracted, and positive extends it.
    ArmLinear,
    /// The engineer arm's second pitch joint, where the forearm hangs from the slide, in radians.
    /// 0 is the forearm at a right angle to the arm, so straight down when the arm is level.
    /// Negative folds it back toward the robot.
    ArmPitch2,
    /// The engineer arm's yaw joint, which swings the forearm sideways, in radians. 0 is centered.
    /// Positive swings it to the right, seen from behind the arm with the forearm hanging down.
    ArmYaw,
    /// The engineer arm's third pitch joint, which tilts the wrist at the end of the forearm, in radians.
    /// 0 is the wrist in line with the forearm. With the forearm hanging down, positive tilts the wrist in toward
    /// the robot and negative tilts it outward.
    ArmPitch3,
    /// The engineer arm's roll joint, which spins the claw about the wrist, in radians. 0 is the jaws opening left and
    /// right. Positive is counterclockwise, seen from above with the wrist hanging down.
    ArmRoll,
    /// How far apart the jaws of the engineer's claw are, in meters. 0 is closed, and positive is open.
    ClawGap,

    /// Counts the number of states. This should always be last.
    /// Keep the number of states even, so that the Rust and C++ structs match without padding.
    StateNameCount
};

/// @brief StateOrder represents the different orders of states that we can control and estimate.
enum class StateOrder : uint32_t {
    Position,
    Velocity,
    Acceleration,
};

/// @brief Generic Limit type with a min and a max.
struct Limit {
    /// @brief The minimum value
    float min = 0.0;
    /// @brief The maximum value
    float max = 0.0;
};

/// @brief StateLimit represents the limits for all orders of a state. States are governed by these values.
struct StateLimit {
    /// @brief The limits for the position order
    Limit position;
    /// @brief The limits for the velocity order
    Limit velocity;
    /// @brief The limits for the acceleration order
    Limit acceleration;
};

/// @brief The `State` struct represents the configuration for a state, including its reference limits, governor type,
/// whether it is wrapping, and its name.
struct State : Comms::CommsData {
    /// @brief The reference limits for this state. The reference governor uses these values to determine how to limit
    /// the reference state that the controllers are trying to achieve.
    StateLimit reference_limits;
    /// @brief The physical limits for this state.
    StateLimit physical_limits;
    /// @brief The governor type for this state. This determines whether the reference governor limits the position,
    /// velocity, or acceleration reference for this state.
    StateOrder governor_type = StateOrder::Position;
    /// @brief whether this state's position value wraps between the position reference limits.
    uint32_t is_wrapping = 0;
    /// @brief Name of this state
    StateName name = StateName::UnsetStateName;
    /// @brief The maximum acceptable error between the estimate and target for this state before entering safety mode
    float max_controller_error = 0.0f;
    /// @brief The maximum time in microseconds that a check (controller error or estimator state violation) can exceed
    /// its limit before entering safety mode
    uint32_t max_error_exceed_time_us = 0;
};

}; // namespace Cfg