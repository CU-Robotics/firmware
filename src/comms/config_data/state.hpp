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
    ArmPitch1,
    ArmLinear,
    ArmPitch2,
    ArmYaw,
    ArmPitch3,
    ArmRoll,
    /// How far apart the claw's jaws are, in meters: 0 is closed. Keep the number of states even (16), so that rust and
    /// cpp structs can work without having padding
    ClawGap,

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