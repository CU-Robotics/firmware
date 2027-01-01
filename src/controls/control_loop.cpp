#include "control_loop.hpp"

#include <Arduino.h>
#include <cmath>

#include "utils/system_log.hpp"

ControlLoop::ControlLoop(const std::vector<Cfg::State> &state_configs)
    : m_governor(state_configs), m_estimates(state_configs), m_references(state_configs), m_targets(state_configs) {
    for (const auto &state_config : state_configs) {
        if (state_config.name == Cfg::StateName::LowerFeeder) {
            m_has_lower_feeder = true;
        } else if (state_config.name == Cfg::StateName::Feeder) {
            m_has_feeder = true;
        }
    }
}

void ControlLoop::init(const Cfg::RobotConfig &config, SensorManager &sensor_manager, CANManager &can_manager,
                       const RefData &ref_data) {
    m_can = &can_manager;
    m_estimator_manager.init(config.estimators, sensor_manager, can_manager, ref_data);

    // generate controller outputs based on governed references and estimated
    // state
    m_controller_manager.init(config.controllers, can_manager, config.states, ref_data);
}

void ControlLoop::set_hive_targets(const State::Raw states[NUM_STATES]) {
    m_targets.from_comms_packet(states);
    if (m_has_feeder) {
        m_last_feed = m_targets[Cfg::StateName::Feeder].get_position();
    }
}

void ControlLoop::override_estimates(const RobotStateArray &states) {
    m_estimates = states;
    m_override_request = true;
}

void ControlLoop::update_estimates() {
    m_estimator_manager.step(m_estimates, m_override_request);
    m_override_request = false;
}

void ControlLoop::update_controls(const ControlInputs &inputs) {
    recover_jammed_feeder(inputs);

    // if first loop set target state to estimated state
    if (m_is_first_loop) {
        m_governor.set_reference_array(m_estimates);
        m_is_first_loop = false;
    }

    if (inputs.mode_changed) {
        m_governor.set_reference_array(m_estimates);
    }

    if (inputs.fast_mode) {
        apply_fast_mode(m_targets, m_estimates[Cfg::StateName::ChassisHeading].get_position(), m_fast_mode_engaged);
    }

    // reference govern
    m_references = m_governor.step_reference_array(m_targets);

    // generate motor outputs from controls
    m_controller_manager.step(m_references, m_estimates, m_targets, m_safety_state.is_safety_mode_active());
}

bool ControlLoop::check_safety(const SafetyInputs &inputs) {
    m_safety_state.evaluate(inputs.pre_flight_flags, inputs.transmitter_safety, inputs.configured, inputs.slow_loop,
                            inputs.gimbal_power);
    m_motors_armed = m_safety_state.motors_armed();

    if (!m_motors_armed) {
        // TODO: Reset all controller integrators here
        m_can->zero_all_motors();
        hold_feeder_position();
    }

    return m_motors_armed;
}

void ControlLoop::recover_jammed_feeder(const ControlInputs &inputs) {
    if (!m_has_feeder) {
        return;
    }

    float current_feed = m_estimates[Cfg::StateName::Feeder].get_position();
    float target_feed = m_targets[Cfg::StateName::Feeder].get_position();
    if ((m_feed - current_feed > 2 && inputs.teensy_mode) || (target_feed - current_feed > 2 && inputs.hive_mode)) {
        SystemLog.error(Subsystem::GENERAL,
                        "Feeder is lowkey jammed. current ball count: %f, feed: %f, hive target: %f\n", current_feed,
                        m_feed, target_feed);
        m_feed = current_feed + 1;
        m_governor.set_position_reference(Cfg::StateName::Feeder, m_feed);
    }
}

void ControlLoop::hold_feeder_position() {
    if (!m_has_feeder) {
        return;
    }

    m_governor.hold_position(Cfg::StateName::Feeder, m_estimates[Cfg::StateName::Feeder].get_position());
    if (m_has_lower_feeder) {
        m_governor.hold_position(Cfg::StateName::LowerFeeder, m_estimates[Cfg::StateName::LowerFeeder].get_position());
    }

    Cfg::StateName fed_state = m_has_lower_feeder ? Cfg::StateName::LowerFeeder : Cfg::StateName::Feeder;
    float current_feed = m_estimates[fed_state].get_position();

    // Snap the manual feed target to a whole ball so re-arming doesn't advance the feeder
    float whole_balls = floor(current_feed);
    m_feed = (current_feed - whole_balls > FEED_ROUND_UP_FRACTION) ? whole_balls + 1 : whole_balls;
    m_last_feed = m_feed;
}

void apply_fast_mode(RobotStateArray &targets, float chassis_heading, bool &engaged) {
    float chassis_vel_x = targets[Cfg::StateName::ChassisX].get_velocity();
    float chassis_vel_y = targets[Cfg::StateName::ChassisY].get_velocity();
    float input_mag = sqrtf((chassis_vel_x * chassis_vel_x) + (chassis_vel_y * chassis_vel_y));

    constexpr float FAST_MODE_ENTER = 0.3f;
    constexpr float FAST_MODE_EXIT = 0.1f;
    // Hystersis to prevent twitching in and out of fast mode
    if (input_mag > FAST_MODE_ENTER) {
        engaged = true;
    } else if (input_mag < FAST_MODE_EXIT) {
        engaged = false;
    }

    if (engaged) {
        float stick_angle = atan2f(chassis_vel_y, chassis_vel_x);

        // Find the nearest 45 degree diagonal to our current heading
        constexpr float pi_over_4 = PI / 4.0f;
        constexpr float pi_over_2 = PI / 2.0f;

        float offset = chassis_heading - stick_angle;
        float snapped_offset = roundf((offset - pi_over_4) / pi_over_2) * pi_over_2 + pi_over_4;

        float target_angle = stick_angle + snapped_offset;

        // Shortest path to the target diagonal
        float error = target_angle - chassis_heading;
        while (error > PI)
            error -= 2 * PI;
        while (error < -PI)
            error += 2 * PI;
        // P controller
        constexpr float kp = 5.0f;
        float auto_spin_vel = error * kp;
        targets[Cfg::StateName::ChassisHeading].set_velocity(auto_spin_vel);
    }
}
