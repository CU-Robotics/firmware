#pragma once

#include "comms/config_data/robot_config.hpp" // for RobotConfig
#include "comms/data/comms_data.hpp"          // for CommsData
#include "comms/data/data_structs.hpp"        // for shared data structs
#include "utils/sd/sd_manager.hpp"            // for SdManager

#include <optional>

namespace Comms {

/// @brief Megastruct for receiving data from Hive, filled on firmware.
struct HiveData {
    /// @brief Set a data section in the mega struct.
    /// @param data The data to be set.
    void set_data(CommsData *data);

    /// @brief Add a config packet to the desired vector and additionally save to sd card.
    /// @tparam T The config packet struct type.
    /// @param packet The packet to save to the vector.
    /// @param struct_vector The vector of the config packets to save to.
    template <typename T> void save_config_packet(T *packet, std::vector<T> &struct_vector) {
        // TODO: same as in set_data
        if (config.is_configured())
            return;
        struct_vector.push_back(*packet);
        config.num_sections_received++;
        if (config_file.has_value()) {
            Serial.printf("Saved conifg packet to sd card, bytes written: %lu\n", sizeof(*packet));
            (config_file.value()).write(reinterpret_cast<uint8_t *>(packet), sizeof(*packet));
        }
    }

    /// @brief Test data
    TestData test_data;
    /// @brief Big test data
    BigTestData big_test_data;
    /// @brief data for measuring 2 way latency
    TestLatencyData latency_data;

    /// @brief Target state received from Hive; This is used as a reference for firmware to follow using its reference
    /// governor, state estimator and controllers.
    TargetState target_state_data;

    /// @brief Override state received from Hive; This is used to override the robot state estimate on firmware with a
    /// new one.
    OverrideState override_state_data;

    /// @brief stores any information relating to stereo hardware sync control
    HardwareStereoSyncControl stereo_control;

    /// @brief The configuration data filled as config sections are received over comms. This should only be used after
    /// all config sections have been received.
    Cfg::RobotConfig config;
    /// @brief The sd card file which will store config packets as they are recieved to be used later on boot-up. Will be std::nullopt if something went wrong creating it.
    std::optional<SdFile> config_file;
};

} // namespace Comms
