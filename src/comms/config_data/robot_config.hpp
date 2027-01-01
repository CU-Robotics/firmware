#pragma once

#include "comms/config_data/controller.hpp"  // for Controller
#include "comms/config_data/estimator.hpp"   // for LowLevelEstimator, HighLevelEstimator
#include "comms/config_data/motor.hpp"       // for Motor
#include "comms/config_data/sensor.hpp"      // for BuffEncoder, IcmImu, D200Lidar, RealsenseCamera
#include "comms/config_data/state.hpp"       // for StateConfig
#include "comms/config_data/transmitter.hpp" // for Transmitter
#include <cstdint>
#include <vector> // for std::vector

namespace Cfg {
/// @brief The specific robot that this config is for.
enum class RobotID : uint32_t {
    UnsetRobotID,
    Hero,
    Engineer,
    Standard3,
    Standard4,
    Standard5,
    Aerial,
    Sentry,
    Dart,
    Radar,
    Outpost,
    Base,
};
/// @brief The `ConfigStart` struct is the first packet sent from comms to controls to indicate the start of the config
/// transmission.
struct ConfigStart : Comms::CommsData {
    /// @brief What robot this config is for
    RobotID robot = RobotID::UnsetRobotID;
    /// @brief The total number of config sections that will be sent after this packet. This is used to determine when
    /// the entire config has been received.
    uint32_t num_config_sections = 0;
    /// @brief Default constructor
    ConfigStart()
        : Comms::CommsData(Comms::TypeLabel::ConfigStart, Comms::PhysicalMedium::HID, Comms::Priority::High,
                           sizeof(ConfigStart)) {}
};

/// @brief How long to wait for the next config packet before starting the config again. Hive sends one every 200 ms.
constexpr uint32_t CONFIG_STALL_TIMEOUT_US = 2'000'000;

/// @brief Mega struct that contains all of the configuration data for the robot.
struct RobotConfig {
    /// @brief Received config start data
    ConfigStart config_start;
    /// @brief List of all received controller configs
    std::vector<Controller> controllers = {};
    /// @brief List of all received buff encoder configs
    std::vector<BuffEncoder> buff_encoders = {};
    /// @brief List of all received rev encoder configs
    std::vector<RevEncoder> rev_encoders = {};
    /// @brief List of all received icm imu configs
    std::vector<IcmImu> icm_imus = {};
    /// @brief List of all received lsm imu configs
    std::vector<LsmImu> lsm_imus = {};
    /// @brief List of all received d200 lidar configs
    std::vector<D200Lidar> d200_lidars = {};
    /// @brief List of all received limit switch configs
    std::vector<LimitSwitch> limit_switches = {};
    /// @brief List of all received stereo camera trigger configs
    std::vector<StereoCamTrigger> stereo_cam_triggers = {};
    /// @brief List of all received estimator configs
    std::vector<Estimator> estimators = {};
    /// @brief List of all received state configs
    std::vector<State> states = {};
    /// @brief List of all received motor configs
    std::vector<Motor> motors = {};
    /// @brief Receieved transmitter config.
    Transmitter transmitter;
    /// @brief Whether the transmitter config arrived.
    bool transmitter_received = false;
    /// @brief The number of different config sections received so far. Duplicates are not counted.
    uint32_t num_sections_received = 0;
    /// @brief When the last config packet arrived, from micros().
    uint32_t last_packet_us = 0;

    /// @brief Whether this config is fully configured or not.
    /// @return true if the number of config sections received matches the number of config sections expected according
    /// to the config start packet, false otherwise.
    bool is_configured() const {
        if (num_sections_received == config_start.num_config_sections && config_start.num_config_sections != 0) {
            return true;
        } else if (num_sections_received > config_start.num_config_sections) {
            // should never happen
            // assert(false && "Received more config sections than expected");
        }
        return false;
    }

    /// @brief Whether hive stopped partway through the config, because a packet was lost or hive restarted.
    /// @param now_us The current time from micros().
    /// @return true if the config has started, is not complete, and no packet arrived for CONFIG_STALL_TIMEOUT_US.
    bool is_stalled(uint32_t now_us) const {
        return config_start.num_config_sections != 0 && !is_configured() &&
               now_us - last_packet_us > CONFIG_STALL_TIMEOUT_US;
    }
};

} // namespace Cfg