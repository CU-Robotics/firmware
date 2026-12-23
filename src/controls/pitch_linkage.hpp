#pragma once

#include "arm_linkage.hpp"

/// @brief The crank and coupler that drive the engineer arm's Pitch 1 joint.
/// @details The motor turns a short crank, and a coupler joins the crank's end to a point on the arm. The joint
/// angle is Arm Pitch 1's: 0 with the arm level, negative as it rises. The crank angle is measured at the crank's
/// shaft from the direction pointing horizontally from it to the arm's pivot, positive the same way as the joint.
///
/// The crank could turn all the way round, and the arm would rock between the two angles where crank and coupler
/// are in line (its dead centers): about -0.7145 and 0.0007 rad. The robot uses the crank's half turn between
/// them, about -4.41 to -0.47 rad. Level is only 0.07 rad of crank from a dead center, so the crank turns about
/// 46 times as fast as the arm there, 9 times with the arm at -0.698, and 3.9 times in the middle.
namespace pitch_linkage {
/// @brief Crank angle that puts the arm at a joint angle.
/// @param joint Joint angle in radians. Past a dead center, where the arm can't go, the result is that dead center's.
/// @return Crank angle in radians, continuous over the arm's whole range.
float crank_from_joint(float joint);

/// @brief Joint angle the arm is at for a crank angle: the inverse of crank_from_joint.
/// @param crank Crank angle in radians. Any angle is valid, as the crank can turn all the way round.
/// @return Joint angle in radians.
float joint_from_crank(float crank);

/// @brief How fast the crank turns for each rad/s of the joint: the derivative of crank_from_joint.
/// @param joint Joint angle in radians.
/// @return Crank radians per joint radian. Always positive and finite: it stops growing right next to a dead center.
float crank_ratio(float joint);

/// @brief This linkage, to hand to a controller or estimator.
inline constexpr ArmLinkage LINKAGE{joint_from_crank, crank_ratio};
} // namespace pitch_linkage
