#pragma once

#include <map>
#include <memory>

#include "comms/config_data/robot_config.hpp"
#include "sensors/sensor.hpp"
#include "sensors/source.hpp"

/// @brief Stands in for the sensor manager, whose sensors need SPI and DMA. It has only the sensors a test adds.
class SensorManager {
  public:
    /// @brief Get a sensor by name, as a source
    /// @return The source, or nullptr if the test didn't add it
    template <Source T> std::shared_ptr<T> get_source_by_name(const Cfg::SensorName &name) {
        auto sensor = sensors.find(name);
        return sensor == sensors.end() ? nullptr : std::dynamic_pointer_cast<T>(sensor->second);
    }

    /// @brief Sensors added by the test
    std::map<Cfg::SensorName, std::shared_ptr<Sensor>> sensors;
};
