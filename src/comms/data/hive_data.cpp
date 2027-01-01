#include "hive_data.hpp"
#include "comms/config_data/sensor.hpp"
#include "comms_data.hpp"

#include <Arduino.h> // for Serial, delay, micros
#include <vector>    // for std::vector

extern "C" void reset_teensy(void);

namespace Comms {

namespace {

/// @brief Store a config section, replacing the stored one if a section with the same name already arrived.
/// @param sections The sections of this type received so far.
/// @param section The section that arrived.
/// @param name The member that identifies a section of this type.
/// @return The number of new sections: 1, or 0 if this one was a duplicate.
template <typename Section, typename Name>
uint32_t store_section(std::vector<Section> &sections, const Section &section, Name Section::*name) {
    for (Section &stored : sections) {
        if (stored.*name == section.*name) {
            stored = section;
            return 0;
        }
    }
    sections.push_back(section);
    return 1;
}

} // namespace

void HiveData::set_data(CommsData *data) {
    // Serial.printf("HiveData::set_data received type label %d\n", static_cast<uint8_t>(data->type_label));
    // The running robot uses this config, so a late or repeated section must not change it.
    const bool is_config_section =
        data->type_label >= TypeLabel::ControllerConfig && data->type_label <= TypeLabel::TransmitterConfig;
    if (is_config_section && config.is_configured()) {
        Serial.printf("Ignoring config section type %u: already configured\n", static_cast<uint32_t>(data->type_label));
        return;
    }
    if (is_config_section) {
        config.last_packet_us = micros();
    }

    // place the data in the mega struct
    switch (data->type_label) {
    case TypeLabel::TestData: {
        TestData *test = static_cast<TestData *>(data);
        // TODO: why does doing test_data = *test; not work?
        memcpy(&test_data, test, sizeof(TestData));
        break;
    }
    case TypeLabel::BigTestData: {
        BigTestData *big_test = static_cast<BigTestData *>(data);
        memcpy(&big_test_data, big_test, sizeof(BigTestData));
        // big_test_data = *static_cast<BigTestData*>(data);
        break;
    }
    case TypeLabel::TargetState: {
        TargetState *target = static_cast<TargetState *>(data);
        memcpy(&target_state_data, target, sizeof(TargetState));
        // target_state = *static_cast<TargetState*>(data);
        break;
    }
    case TypeLabel::OverrideState: {
        OverrideState *o_state = static_cast<OverrideState *>(data);
        Serial.printf("Received override state\n");
        memcpy(&override_state_data, o_state, sizeof(OverrideState));
        // override_state = *static_cast<OverrideState*>(data);
        break;
    }
    case TypeLabel::ConfigStart: {
        Cfg::ConfigStart *config_start = static_cast<Cfg::ConfigStart *>(data);
        if (config.is_configured()) {
            Serial.printf("Recieved config start packet with %d sections; rebooting teensy to reconfigure.\n",
                          config.config_start.num_config_sections);
            delay(100);
            reset_teensy();
        }
        // Drop sections from an earlier attempt, or they would be counted twice.
        config = Cfg::RobotConfig{};
        config.config_start = *config_start;
        config.last_packet_us = micros();

        break;
    }
    case TypeLabel::ControllerConfig: {
        Cfg::Controller *controller = static_cast<Cfg::Controller *>(data);
        config.num_sections_received +=
            store_section(config.controllers, *controller, &Cfg::Controller::controller_type);
        Serial.printf("Controller %u received\n", static_cast<uint32_t>(controller->controller_type));
        break;
    }
    case TypeLabel::MotorConfig: {
        Cfg::Motor *motor = static_cast<Cfg::Motor *>(data);
        config.num_sections_received += store_section(config.motors, *motor, &Cfg::Motor::motor_name);
        Serial.printf("Motor %u received\n", static_cast<uint32_t>(motor->motor_name));
        break;
    }
    case TypeLabel::StateConfig: {
        Cfg::State *state_info = static_cast<Cfg::State *>(data);
        config.num_sections_received += store_section(config.states, *state_info, &Cfg::State::name);
        Serial.printf("State %u received\n", static_cast<uint32_t>(state_info->name));
        break;
    }
    case TypeLabel::BuffEncoderConfig: {
        Cfg::BuffEncoder *buff_encoder = static_cast<Cfg::BuffEncoder *>(data);
        config.num_sections_received +=
            store_section(config.buff_encoders, *buff_encoder, &Cfg::BuffEncoder::encoder_name);
        Serial.printf("Buff encoder %u received\n", static_cast<uint32_t>(buff_encoder->encoder_name));
        break;
    }
    case TypeLabel::IcmImuConfig: {
        Cfg::IcmImu *icm_imu = static_cast<Cfg::IcmImu *>(data);
        config.num_sections_received += store_section(config.icm_imus, *icm_imu, &Cfg::IcmImu::imu_name);
        Serial.printf("ICM IMU %u received\n", static_cast<uint32_t>(icm_imu->imu_name));
        break;
    }
    case TypeLabel::D200LidarConfig: {
        Cfg::D200Lidar *d200_lidar = static_cast<Cfg::D200Lidar *>(data);
        config.num_sections_received += store_section(config.d200_lidars, *d200_lidar, &Cfg::D200Lidar::lidar_name);
        Serial.printf("D200 Lidar %u received\n", static_cast<uint32_t>(d200_lidar->lidar_name));
        break;
    }
    case TypeLabel::EstimatorConfig: {
        Cfg::Estimator *estimator = static_cast<Cfg::Estimator *>(data);
        config.num_sections_received += store_section(config.estimators, *estimator, &Cfg::Estimator::estimator_type);
        Serial.printf("Estimator %u received\n", static_cast<uint32_t>(estimator->estimator_type));
        break;
    }
    case TypeLabel::StereoCameraTriggerConfig: {
        Cfg::StereoCamTrigger *stereo_camera_trigger = static_cast<Cfg::StereoCamTrigger *>(data);
        config.num_sections_received += store_section(config.stereo_cam_triggers, *stereo_camera_trigger,
                                                      &Cfg::StereoCamTrigger::camera_trigger_name);
        Serial.printf("Stereo camera trigger %u received\n",
                      static_cast<uint32_t>(stereo_camera_trigger->camera_trigger_name));
        break;
    }
    case TypeLabel::TransmitterConfig: {
        Cfg::Transmitter *transmitter = static_cast<Cfg::Transmitter *>(data);
        config.transmitter = *transmitter;
        if (!config.transmitter_received) {
            config.transmitter_received = true;
            config.num_sections_received++;
        }
        Serial.printf("Transmitter %u received\n", static_cast<uint32_t>(transmitter->transmitter_type));
        break;
    }
    case TypeLabel::StereoCameraSignalCounterSync: {
        StereoCameraSignalCounterSync *counter_sync_request = static_cast<StereoCameraSignalCounterSync *>(data);
        stereo_control.counter_sync_pending = true;
        Serial.printf("Stereo camera counter sync request for %u received\n",
                      static_cast<uint32_t>(counter_sync_request->camera_trigger_name));
        break;
    }
    case TypeLabel::TestLatencyData: {
        TestLatencyData *latency_data_ = static_cast<TestLatencyData *>(data);
        memcpy(&latency_data, latency_data_, sizeof(TestLatencyData));
        break;
    }
    default:
        safety::safety_procedure("HiveData::set_data: Invalid type label given to place in mega struct: %u\n",
                                 safety::errorSeverity::Warning, static_cast<uint32_t>(data->type_label));
    }
}

} // namespace Comms
