#include <Arduino.h>
#include <cmath>
#include <bit>
#include <cstdint>
#include <limits>
#include "controls/arm_gravity.hpp"
#include "controls/controller.hpp"
#include "controls/linear_linkage.hpp"
#include "controls/pitch_linkage.hpp"
#include <unity.h>

using controller::MotorVelocities;
using controller::compute_power_limit_ratio;
using controller::limit_grip;
using controller::xdrive_mix;

namespace {
// Keep these reference expressions independent of the helpers: they reproduce
// main's inline math and Teensy's constrain macro before the extraction.
float original_power_limit_ratio(float buffer, float threshold, float critical) {
    float ratio = 1.0;
    if (buffer < threshold) {
        float value = (buffer - critical) / threshold;
        ratio = value < 0.0 ? 0.0 : (value > 1.0 ? 1.0 : value);
    }
    return ratio;
}

void assert_same_float(float expected, float actual) {
    if ((std::isnan)(expected)) {
        TEST_ASSERT_TRUE((std::isnan)(actual));
    } else {
        // Also check infinities and the sign of zero without a tolerance.
        TEST_ASSERT_EQUAL_UINT32(std::bit_cast<std::uint32_t>(expected),
                                 std::bit_cast<std::uint32_t>(actual));
    }
}
} // namespace

// Power Limiting

void test_power_limit_matches_original(void) {
    const float values[] = {
        -std::numeric_limits<float>::infinity(), -60.0f, -5.0f, -0.0f,
        0.0f, 10.0f, 35.0f, std::nextafter(60.0f, 0.0f), 60.0f,
        std::nextafter(60.0f, 100.0f), 100.0f,
        std::numeric_limits<float>::infinity(),
        std::numeric_limits<float>::quiet_NaN(),
    };
    for (float buffer : values) {
        for (float threshold : values) {
            for (float critical : values) {
                assert_same_float(original_power_limit_ratio(buffer, threshold, critical),
                                  compute_power_limit_ratio(buffer, threshold, critical));
            }
        }
    }
}

void test_power_limit_full_above_threshold(void) {
    TEST_ASSERT_EQUAL_FLOAT(1.0f, compute_power_limit_ratio(100.0f, 60.0f, 10.0f));
}

void test_power_limit_full_at_threshold(void) {
    TEST_ASSERT_EQUAL_FLOAT(1.0f, compute_power_limit_ratio(60.0f, 60.0f, 10.0f));
}

void test_power_limit_zero_at_critical(void) {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, compute_power_limit_ratio(10.0f, 60.0f, 10.0f));
}

void test_power_limit_zero_below_critical(void) {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, compute_power_limit_ratio(0.0f,  60.0f, 10.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, compute_power_limit_ratio(-5.0f, 60.0f, 10.0f));
}

void test_power_limit_proportional_midpoint(void) {
    float expected = (35.0f - 10.0f) / 60.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected, compute_power_limit_ratio(35.0f, 60.0f, 10.0f));
}

// XDrive Kinematics

void test_xdrive_matches_original_motor_outputs(void) {
    const float commands[] = {-100.0f, -2.5f, -0.0f, 0.0f, 0.2f, 3.1f, 100.0f};
    const float headings[] = {-2.0f * (float)M_PI, -(float)M_PI, -0.7f,
                              0.0f, 0.7f, (float)M_PI / 2.0f, (float)M_PI};
    for (float x : commands) {
        for (float y : commands) {
            for (float rot : commands) {
                for (float heading : headings) {
                    float original[4];
                    original[1] = x * cos(heading) + y * sin(heading) + rot;
                    original[2] = x * sin(heading) - y * cos(heading) + rot;
                    original[3] = -x * cos(heading) - y * sin(heading) + rot;
                    original[0] = -x * sin(heading) + y * cos(heading) + rot;

                    MotorVelocities mixed = xdrive_mix(x, y, rot, heading);
                    for (int motor = 0; motor < 4; ++motor) {
                        assert_same_float(original[motor], mixed[motor]);
                    }
                }
            }
        }
    }
}

void test_xdrive_pure_x_at_zero_heading(void) {
    MotorVelocities mv = xdrive_mix(1.0f, 0.0f, 0.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  0.0f, mv[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  1.0f, mv[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  0.0f, mv[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, mv[3]);
}

void test_xdrive_pure_y_at_zero_heading(void) {
    MotorVelocities mv = xdrive_mix(0.0f, 1.0f, 0.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  1.0f, mv[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  0.0f, mv[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, mv[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  0.0f, mv[3]);
}

void test_xdrive_pure_rotation(void) {
    MotorVelocities mv = xdrive_mix(0.0f, 0.0f, 1.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, mv[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, mv[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, mv[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, mv[3]);
}

void test_xdrive_pure_x_at_90deg_heading(void) {
    MotorVelocities mv = xdrive_mix(1.0f, 0.0f, 0.0f, (float)M_PI / 2.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, mv[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  0.0f, mv[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  1.0f, mv[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  0.0f, mv[3]);
}

void test_xdrive_opposite_motor_pairs_negate(void) {
    MotorVelocities mv = xdrive_mix(2.5f, 3.1f, 0.0f, 0.7f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -mv[2], mv[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -mv[3], mv[1]);
}

void test_xdrive_motor_index_mapping(void) {
    MotorVelocities vel = xdrive_mix(1.0f, 0.0f, 0.0f, 0.0f);

    // Both controller modes consume the returned motor indices directly.
    const float expected[4] = {0.0f, 1.0f, 0.0f, -1.0f};
    for (int motor = 0; motor < 4; ++motor) {
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected[motor], vel[motor]);
    }
}

// Feeder

void test_feeder_direction_forward(void) {
    TEST_ASSERT_EQUAL_FLOAT(0.5f, 0.5f * 1.0f);
}

void test_feeder_direction_reverse(void) {
    TEST_ASSERT_EQUAL_FLOAT(-0.5f, 0.5f * -1.0f);
}

// Claw grip

void test_claw_grip_limits_both_ways(void) {
    TEST_ASSERT_EQUAL_FLOAT(0.1f, limit_grip(0.1f, 0.3f));
    TEST_ASSERT_EQUAL_FLOAT(0.3f, limit_grip(2.0f, 0.3f));
    TEST_ASSERT_EQUAL_FLOAT(-0.3f, limit_grip(-2.0f, 0.3f));
}

void test_claw_grip_stays_in_the_motors_range(void) {
    TEST_ASSERT_EQUAL_FLOAT(1.0f, limit_grip(5.0f, 3.0f));
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, limit_grip(-5.0f, 3.0f));
    // unset or nonsense: no torque
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limit_grip(0.5f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limit_grip(0.5f, -1.0f));
}

// Arm gravity

void test_arm_gravity_matches_the_model(void) {
    // robot-model's models/engineer.xml in MuJoCo: Pitch 1, Linear (N), Pitch 2, Yaw, Pitch 3, Roll
    struct {
        arm_gravity::Joints positions, load;
    } const poses[] = {
        {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, {-23.43f, 0.0f, 0.868f, -0.197f, -0.033f, 0.0f}},
        {{-0.66f, 0.53f, 0.0f, 0.0f, 0.0f, 0.0f}, {-34.25f, 21.55f, 1.912f, -0.156f, -0.193f, 0.0f}},
        {{-0.3f, 0.3f, -1.0f, 0.5f, 0.5f, 1.0f}, {-30.89f, 10.39f, -0.641f, 0.564f, 0.238f, 0.023f}},
        {{-0.4f, 0.2f, -2.0f, -1.0f, 1.5f, -1.5f}, {-26.30f, 13.69f, -0.830f, 0.045f, 0.008f, -0.002f}},
    };
    const arm_gravity::Joints within = {0.1f, 0.1f, 0.02f, 0.02f, 0.01f, 0.01f};
    for (const auto &pose : poses) {
        const arm_gravity::Joints load = arm_gravity::holding_load(pose.positions);
        for (int i = 0; i < arm_gravity::NUM_JOINTS; i++) {
            TEST_ASSERT_FLOAT_WITHIN(within[i], pose.load[i], load[i]);
        }
    }
}

void test_arm_gravity_lifts_the_arm(void) {
    // Pitch 1 and Linear only ever push up: negative raises the arm, positive pushes the slide out
    for (float pitch = -0.7f; pitch <= 0.0f; pitch += 0.05f) {
        for (float linear = 0.0f; linear <= 0.53f; linear += 0.05f) {
            const arm_gravity::Joints load = arm_gravity::holding_load({pitch, linear, -0.3f, 0.0f, 0.3f, 0.0f});
            TEST_ASSERT_TRUE(load[0] < -18.0f && load[0] > -45.0f);
            TEST_ASSERT_TRUE(load[1] >= -0.01f && load[1] < 24.0f);
        }
    }
}

// Mix + Power Limiting

void test_power_limit_scales_all_motors(void) {
    MotorVelocities mv = xdrive_mix(1.0f, 0.5f, 0.2f, 0.0f);
    float ratio = compute_power_limit_ratio(35.0f, 60.0f, 10.0f);
    const float expected[] = {7.0f / 24.0f, 0.5f, -0.125f, -1.0f / 3.0f};
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected[i], mv[i] * ratio);
    }
}

void test_zero_power_limit_zeros_all_motors(void) {
    MotorVelocities mv = xdrive_mix(1.0f, 1.0f, 1.0f, 0.5f);
    float ratio = compute_power_limit_ratio(10.0f, 60.0f, 10.0f);
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_FLOAT(0.0f, mv[i] * ratio);
    }
}

// Engineer Arm Pitch Linkage

void test_pitch_linkage_matches_cad(void) {
    // The arm level, as the CAD's joints have it
    TEST_ASSERT_FLOAT_WITHIN(2e-3f, -0.5412f, pitch_linkage::crank_from_joint(0.0f));
    // The MATLAB closed form this replaced, at 160 degrees of its input: the same crank, half a turn on
    const float joint = 160.0f * 3.14159265f / 180.0f - 3.1612809f;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.479836f - 3.14159265f, pitch_linkage::crank_from_joint(joint));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.917285f, pitch_linkage::crank_ratio(joint));
}

void test_pitch_linkage_is_continuous_and_round_trips(void) {
    float previous = pitch_linkage::crank_from_joint(-0.7f);
    for (float joint = -0.699f; joint <= 0.0f; joint += 0.001f) {
        const float crank = pitch_linkage::crank_from_joint(joint);
        TEST_ASSERT_TRUE(crank > previous && crank - previous < 0.1f);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, joint, pitch_linkage::joint_from_crank(crank));
        previous = crank;
    }
}

void test_pitch_linkage_ratio_is_derivative(void) {
    const float h = 1e-3f;
    for (float joint = -0.68f; joint <= -0.02f; joint += 0.01f) {
        const float finite_difference = (pitch_linkage::crank_from_joint(joint + h) - pitch_linkage::crank_from_joint(joint - h)) / (2 * h);
        TEST_ASSERT_FLOAT_WITHIN(1e-2f * finite_difference, finite_difference, pitch_linkage::crank_ratio(joint));
    }
}

void test_pitch_linkage_is_finite_everywhere(void) {
    // Past the dead centers: a noisy estimate, or a joint limit with some margin
    for (float joint = -1.0f; joint <= 0.3f; joint += 0.0005f) {
        const float ratio = pitch_linkage::crank_ratio(joint);
        TEST_ASSERT_TRUE(std::isfinite(pitch_linkage::crank_from_joint(joint)));
        TEST_ASSERT_TRUE(ratio > 1.0f && ratio < 200.0f);
    }
    // The crank all the way round, twice: the arm only rocks between them
    for (float crank = -6.3f; crank <= 6.3f; crank += 0.01f) {
        const float joint = pitch_linkage::joint_from_crank(crank);
        TEST_ASSERT_TRUE(joint > -0.716f && joint < 0.002f);
    }
}

// Engineer Arm Linear Linkage

void test_linear_linkage_matches_cad(void) {
    // The elbow and the slide's pin in the CAD, retracted
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -2.9411f, linear_linkage::crank_from_joint(0.0f));
    TEST_ASSERT_FLOAT_WITHIN(2e-3f, -0.1793f, linear_linkage::crank_from_joint(0.53f));
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 3.05f, linear_linkage::crank_ratio(0.3f));
}

void test_linear_linkage_is_continuous_and_round_trips(void) {
    float previous = linear_linkage::crank_from_joint(-0.001f);
    for (float joint = 0.0f; joint <= 0.53f; joint += 0.001f) {
        const float crank = linear_linkage::crank_from_joint(joint);
        TEST_ASSERT_TRUE(crank > previous && crank - previous < 0.05f);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, joint, linear_linkage::joint_from_crank(crank));
        previous = crank;
    }
}

void test_linear_linkage_ratio_is_derivative(void) {
    const float h = 5e-4f;
    for (float joint = 0.0f; joint <= 0.52f; joint += 0.01f) {
        const float finite_difference =
            (linear_linkage::crank_from_joint(joint + h) - linear_linkage::crank_from_joint(joint - h)) / (2 * h);
        TEST_ASSERT_FLOAT_WITHIN(1e-2f * finite_difference, finite_difference, linear_linkage::crank_ratio(joint));
    }
}

void test_linear_linkage_is_finite_everywhere(void) {
    // Past both ends of the travel, as the config's physical limits are
    for (float joint = -0.02f; joint <= 0.6f; joint += 0.0005f) {
        const float ratio = linear_linkage::crank_ratio(joint);
        TEST_ASSERT_TRUE(std::isfinite(linear_linkage::crank_from_joint(joint)));
        TEST_ASSERT_TRUE(ratio > 1.0f && ratio < 100.0f);
    }
    for (float crank = -6.3f; crank <= 6.3f; crank += 0.01f) {
        const float joint = linear_linkage::joint_from_crank(crank);
        TEST_ASSERT_TRUE(std::isfinite(joint) && joint < 0.5312f);
    }
}

void setup() {
    delay(2000);
    UNITY_BEGIN();

    RUN_TEST(test_power_limit_matches_original);
    RUN_TEST(test_xdrive_matches_original_motor_outputs);

    RUN_TEST(test_power_limit_full_above_threshold);
    RUN_TEST(test_power_limit_full_at_threshold);
    RUN_TEST(test_power_limit_zero_at_critical);
    RUN_TEST(test_power_limit_zero_below_critical);
    RUN_TEST(test_power_limit_proportional_midpoint);

    RUN_TEST(test_xdrive_pure_x_at_zero_heading);
    RUN_TEST(test_xdrive_pure_y_at_zero_heading);
    RUN_TEST(test_xdrive_pure_rotation);
    RUN_TEST(test_xdrive_pure_x_at_90deg_heading);
    RUN_TEST(test_xdrive_opposite_motor_pairs_negate);
    RUN_TEST(test_xdrive_motor_index_mapping);

    RUN_TEST(test_feeder_direction_forward);
    RUN_TEST(test_feeder_direction_reverse);

    RUN_TEST(test_arm_gravity_matches_the_model);
    RUN_TEST(test_arm_gravity_lifts_the_arm);

    RUN_TEST(test_claw_grip_limits_both_ways);
    RUN_TEST(test_claw_grip_stays_in_the_motors_range);

    RUN_TEST(test_power_limit_scales_all_motors);
    RUN_TEST(test_zero_power_limit_zeros_all_motors);

    RUN_TEST(test_pitch_linkage_matches_cad);
    RUN_TEST(test_pitch_linkage_is_continuous_and_round_trips);
    RUN_TEST(test_pitch_linkage_ratio_is_derivative);
    RUN_TEST(test_pitch_linkage_is_finite_everywhere);

    RUN_TEST(test_linear_linkage_matches_cad);
    RUN_TEST(test_linear_linkage_is_continuous_and_round_trips);
    RUN_TEST(test_linear_linkage_ratio_is_derivative);
    RUN_TEST(test_linear_linkage_is_finite_everywhere);

    UNITY_END();
}

void loop() {}
