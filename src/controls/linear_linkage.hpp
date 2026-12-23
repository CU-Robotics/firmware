#pragma once

#include "arm_linkage.hpp"

/// @brief The crank and coupler that drive the engineer arm's Linear joint.
/// @details The motor turns a crank mounted on the arm, and a coupler joins the crank's end to the slide. The joint
/// position is Arm Linear's: 0 m retracted, positive as the slide goes out. The crank angle is measured at the crank's
/// shaft from the direction the slide goes out in, and increases as it does.
///
/// The crank turns 2.76 rad (-2.94 to -0.18) over the 0.53 m of travel: 15.7 rad per m retracted, 3.05 in the middle
/// and 30 fully out. That is 1.1 mm short of the dead center, where crank and coupler are in line and turning the crank
/// further pulls the slide back in. The slide's force is the motor's torque times that ratio, so it is weakest in the
/// middle.
namespace linear_linkage {
/// @brief Crank angle that puts the slide at a position.
/// @param joint Slide position in meters. Past the dead center, where it can't go, the result is the dead center's.
/// @return Crank angle in radians.
float crank_from_joint(float joint);

/// @brief Slide position for a crank angle: the inverse of crank_from_joint.
/// @param crank Crank angle in radians.
/// @return Slide position in meters.
float joint_from_crank(float crank);

/// @brief How fast the crank turns for each m/s of the slide: the derivative of crank_from_joint.
/// @param joint Slide position in meters.
/// @return Crank radians per meter. Always positive and finite: it stops growing right next to the dead center.
float crank_ratio(float joint);

/// @brief This linkage, to hand to a controller or estimator.
inline constexpr ArmLinkage LINKAGE{joint_from_crank, crank_ratio};
} // namespace linear_linkage
