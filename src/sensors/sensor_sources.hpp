#pragma once

#include <memory>

#include "comms/config_data/sensor.hpp"
#include "sensors/encoder_source.hpp"
#include "sensors/gyro_source.hpp"

/// @brief Where estimators get their measurements, by the name the config gives each sensor.
///
/// Sensors and sources are distinct. A Sensor is a piece of hardware: it owns the device's lifecycle, communication and
/// measurement acquisition. A source (EncoderSource, GyroSource) is only a measurement, however it was acquired or
/// generated. Estimators only see sources, so a simulation can give them its own; on the robot, SensorManager is the
/// one that has them.
class SensorSources {
  public:
    /// @brief Use derived destructor
    virtual ~SensorSources() = default;

    /// @brief Get an encoder. Will trigger safety procedure if there is no encoder with this name
    /// @param name The name of the encoder
    /// @return The encoder
    virtual std::shared_ptr<EncoderSource> get_encoder(Cfg::SensorName name) = 0;

    /// @brief Get a gyro. Will trigger safety procedure if there is no gyro with this name
    /// @param name The name of the gyro, or of the IMU it's part of
    /// @return The gyro
    virtual std::shared_ptr<GyroSource> get_gyro(Cfg::SensorName name) = 0;
};
