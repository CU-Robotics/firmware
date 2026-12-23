#pragma once

/// @brief The maths of a crank and coupler between a motor and an arm joint, for the controllers and estimators that
/// work with either of the arm's two.
struct ArmLinkage {
    /// @brief Joint position (rad or m) for a crank angle (rad).
    float (*joint_from_crank)(float crank);
    /// @brief Crank radians per joint unit at a joint position. The joint gets the crank's torque times this.
    float (*crank_ratio)(float joint);
};
