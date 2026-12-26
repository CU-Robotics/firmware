#pragma once

#include <memory>

#include "comms/config_data/robot_config.hpp"
#include "sensors/sensor.hpp"
#include "sensors/source.hpp"

/// @brief Stands in for the sensor manager, whose sensors need SPI and DMA. It has no sensors.
class SensorManager {
  public:
    /// @brief There are no sensors
    /// @return nullptr
    template <Source T> std::shared_ptr<T> get_source_by_name(const Cfg::SensorName &) { return nullptr; }
};
