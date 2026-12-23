#pragma once

#include <array>

/// @brief How hard gravity pulls on each joint of the engineer's arm, so that its controllers can hold it up without
/// first sagging.
/// @details Works from the mass and center of what each joint carries, which come from the CAD and from estimates for
/// the parts it has no mass for (robot-model's tools/engineer_from_onshape.py prints them). They include the
/// placeholder claw, closed, but not what it holds. It takes the robot as level: on a slope, or leaning, the answer is
/// a little off.
namespace arm_gravity {
/// @brief The arm's joints, from the base out: Pitch 1, Linear, Pitch 2, Yaw, Pitch 3, Roll.
constexpr int NUM_JOINTS = 6;

/// @brief A value for each of the joints, in that order.
using Joints = std::array<float, NUM_JOINTS>;

/// @brief What holds the arm still in a pose.
/// @param positions Joint positions as the arm's states have them, in rad, or m for Linear.
/// @return The torque each joint needs in Nm, or force in N for Linear, positive the way the joint's position is. For a
/// joint driven through a linkage this is at the joint, not at the crank.
Joints holding_load(const Joints &positions);
} // namespace arm_gravity
