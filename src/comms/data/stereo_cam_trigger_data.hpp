#pragma once

#include "comms/config_data/sensor.hpp"
#include "comms/data/comms_data.hpp" // for CommsData
#include "controls/state.hpp"

/// @brief Structure to send stereo cam trigger data to comms.
struct StereoCamTriggerData : Comms::CommsData {
    /// @brief Default constructor that initializes the CommsData with the correct type label, physical medium,
    /// priority, and data size for the StereoCamTriggerData struct.
    StereoCamTriggerData()
        : CommsData(Comms::TypeLabel::StereoCamTriggerData, Comms::PhysicalMedium::Ethernet, Comms::Priority::Medium,
                    sizeof(StereoCamTriggerData)) {}
    /// @brief Constructor that initializes the CommsData with the correct type label, physical medium, priority, and
    /// data size for the StereoCamTriggerData struct, and also sets the camera trigger name.
    /// @param name The name of the camera trigger that this data corresponds to.
    StereoCamTriggerData(Cfg::SensorName name)
        : CommsData(Comms::TypeLabel::StereoCamTriggerData, Comms::PhysicalMedium::Ethernet, Comms::Priority::Medium,
                    sizeof(StereoCamTriggerData)),
          camera_trigger_name(name) {}
    /// @brief The name of the camera trigger that this data corresponds to.
    Cfg::SensorName camera_trigger_name = Cfg::SensorName::UnsetSensorName;
    /// @brief the state of the robot at the time of stereo trigger
    State::Raw state[static_cast<size_t>(Cfg::StateName::StateNameCount)] = {{0, 0, 0}};
    /// @brief the frame count of the camera frames that match with this state
    int frame_count = 0;
    /// @brief PTP time at which the cameras were triggered, in seconds since the Unix epoch. 0 if the clock
    /// wasn't synced.
    /// @note Has to stay after the fields above. Hive versions that don't know about it read only the fields before it.
    double ptp_time = 0.0;

    /// @brief Print the stereo camera trigger data to the serial console for debugging purposes.
    void print() const {
        printf("StereoCamTriggerData - camera_trigger_name: %lu\n", static_cast<unsigned long>(camera_trigger_name));
    }
};

/// @brief comms packet used to reset the frame counters on both stereo cameras
struct StereoCameraSignalCounterSync : Comms::CommsData {
    StereoCameraSignalCounterSync()
        : CommsData(Comms::TypeLabel::StereoCameraSignalCounterSync, Comms::PhysicalMedium::Ethernet,
                    Comms::Priority::High, sizeof(StereoCameraSignalCounterSync)) {}
    /// @brief the name of the stereo camera trigger
    Cfg::SensorName camera_trigger_name = Cfg::SensorName::UnsetSensorName;
};

/// @brief used to keep track of the stereo cam state changes received from hive
struct HardwareStereoSyncControl {
    /// @brief counter sync request is pending and needs to be handled
    bool counter_sync_pending = false;
};
