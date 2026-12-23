#include "arm_gravity.hpp"

#include <cmath>

namespace arm_gravity {
namespace {
constexpr float GRAVITY = 9.81f; // m/s^2

/// @brief A vector in the arm base's frame, or a link's: x along the arm, y left, z up.
using Vector = std::array<float, 3>;

/// @brief Three columns: where a link's x, y and z point in the arm base's frame.
using Frame = std::array<Vector, 3>;

/// @brief A joint and what it carries, up to the next joint. All in the link's own frame, with every joint at 0.
struct Link {
    /// @brief This joint from the one before it, in meters.
    Vector anchor;
    /// @brief Mass, in kg.
    float mass;
    /// @brief Center of mass from this joint, in meters.
    Vector center;
};

/// @brief The arm, as robot-model's tools/engineer_from_onshape.py prints it.
constexpr std::array<Link, NUM_JOINTS> LINKS = {{
    {{0.0000f, 0.0000f, 0.0000f}, 3.151f, {0.2357f, 0.0104f, 0.0030f}},     // Pitch 1
    {{0.0000f, 0.0000f, 0.0000f}, 1.926f, {0.3419f, -0.0086f, 0.0081f}},    // Linear
    {{0.5422f, -0.0492f, 0.0050f}, 0.579f, {0.0456f, 0.0485f, -0.0014f}},   // Pitch 2
    {{0.0718f, 0.0493f, 0.0000f}, 0.633f, {-0.0100f, 0.0138f, -0.1355f}},   // Yaw
    {{-0.0278f, 0.0000f, -0.2009f}, 0.171f, {-0.0022f, 0.0250f, -0.0399f}}, // Pitch 3
    {{-0.0023f, 0.0258f, -0.0561f}, 0.270f, {0.0161f, 0.0000f, -0.0207f}},  // Roll, with the placeholder claw
}};

/// @brief Which of its link's axes (0 is x) each joint turns about or slides along, and which way round.
struct Axis {
    int index;
    float direction;
};
constexpr std::array<Axis, NUM_JOINTS> AXES = {{{1, 1.0f}, {0, 1.0f}, {1, -1.0f}, {0, -1.0f}, {1, 1.0f}, {2, 1.0f}}};
constexpr int LINEAR = 1;

/// @brief Add a vector given in a frame to a point.
void move(Vector &point, const Frame &frame, const Vector &by) {
    for (int k = 0; k < 3; k++) {
        point[k] += frame[0][k] * by[0] + frame[1][k] * by[1] + frame[2][k] * by[2];
    }
}

/// @brief Turn a frame about one of its own axes.
void turn(Frame &frame, int axis, float angle) {
    const float cosine = std::cos(angle);
    const float sine = std::sin(angle);
    Vector &a = frame[(axis + 1) % 3];
    Vector &b = frame[(axis + 2) % 3];
    for (int k = 0; k < 3; k++) {
        const float before = a[k];
        a[k] = cosine * before + sine * b[k];
        b[k] = cosine * b[k] - sine * before;
    }
}
} // namespace

Joints holding_load(const Joints &positions) {
    std::array<Vector, NUM_JOINTS> anchors;
    std::array<Vector, NUM_JOINTS> axes;
    std::array<Vector, NUM_JOINTS> centers;
    Frame frame = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
    Vector point = {0.0f, 0.0f, 0.0f};

    for (int i = 0; i < NUM_JOINTS; i++) {
        const Axis &axis = AXES[i];
        move(point, frame, LINKS[i].anchor);
        for (int k = 0; k < 3; k++) {
            axes[i][k] = axis.direction * frame[axis.index][k];
        }
        if (i == LINEAR) {
            move(point, frame, {positions[i], 0.0f, 0.0f});
        } else {
            turn(frame, axis.index, axis.direction * positions[i]);
        }
        anchors[i] = point;
        centers[i] = point;
        move(centers[i], frame, LINKS[i].center);
    }

    // each joint carries everything from its own link out
    Joints load;
    float weight = 0.0f; // N
    float weight_x = 0.0f;
    float weight_y = 0.0f; // Nm: the weight times where it is
    for (int i = NUM_JOINTS - 1; i >= 0; i--) {
        const float link_weight = LINKS[i].mass * GRAVITY;
        weight += link_weight;
        weight_x += link_weight * centers[i][0];
        weight_y += link_weight * centers[i][1];
        if (i == LINEAR) {
            load[i] = axes[i][2] * weight;
        } else {
            // the axis along the moment of an upward force that carries the weight
            const float x = weight_x - anchors[i][0] * weight;
            const float y = weight_y - anchors[i][1] * weight;
            load[i] = axes[i][0] * y - axes[i][1] * x;
        }
    }
    return load;
}
} // namespace arm_gravity
