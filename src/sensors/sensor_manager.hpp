#pragma once

#include <SPI.h>
#include <concepts>
#include <map>
#include <memory>

#include "comms/config_data/robot_config.hpp"
#include "sensors/ICM20649.hpp"
#include "sensors/buff_encoder.hpp"
#include "sensors/sensor.hpp"
#include "sensors/source.hpp"

#include "utils/safety.hpp"

// EventResponder spi_event;
/// @class SensorManager
/// @brief Class to manage sensors on the robot
class SensorManager {
  public:
    /// @brief Constructor for the SensorManager class
    SensorManager();

    /// @brief Destructor for the SensorManager class
    ~SensorManager();

    /// @brief Initialize the sensor manager with configuration data. This will configure and initialize all sensors.
    /// @param config_data The configuration data to use to initialize the sensor manager and all sensors
    /// @param isr_safe_map to bind local state map with estimated state map
    void init(const Cfg::RobotConfig &config_data, RobotStateArray &isr_safe_map);

    /// @brief Configure the sensors based on the configuration data
    /// @param config_data The configuration data to use to configure the sensors
    void configure_sensors(const Cfg::RobotConfig &config_data);

    /// @brief Call each sensor's init function
    /// @param isr_safe_map for binding to estimated state
    void initialize_sensors(RobotStateArray &isr_safe_map);

    /// @brief calls IMU's request_read function and start first encoder's dma transfer
    void request_read();

    /// @brief Call each sensor's read function to update their data
    void read();

    /// @brief Block until every buff encoder and ICM that an estimator uses has a valid reading.
    /// Never gives up, so a sensor that recovers or is reseated lets boot continue without a
    /// power cycle. Logs the sensors still missing every 500 ms.
    /// Leaves a new read cycle requested on return, like request_read().
    void wait_for_first_read();

    /// @brief Whether any buff encoder or ICM that an estimator uses is stale
    /// @param log_stale log the name of each stale sensor
    /// @return true if a sensor an estimator relies on has no recent valid reading
    bool required_sensors_stale(bool log_stale = false);
    /// @brief Call each sensor's send_to_comms function to send their data to comms
    void send_to_comms();
    /// @brief Triggers the live dashboard for any supported sensors
    void print_sensors_live();
    /// @brief Interupt Service Routine for buff encoders
    void encoder_isr();
    /// @brief static Wrapper for buff encoder ISR
    /// @param spi_event is required to pass encoder_isr into attach_intterupt();
    static void encoder_isr_wrapper(EventResponderRef spi_event);

    /// @brief Get a sensor by its name and type. Will trigger safety procedure if the sensor is not found or is not of
    /// the requested type.
    /// @param name The name of the sensor to get
    /// @tparam SensorType The type of the sensor to get, must be derived from the Sensor class
    /// @return A shared pointer to the sensor with the requested name and type
    template <typename SensorType>
        requires std::derived_from<SensorType, Sensor>
    std::shared_ptr<SensorType> get_sensor_by_name(const Cfg::SensorName &name) {
        return lookup<SensorType>(name);
    }

    /// @brief Get a source by its name and type. Will trigger safety procedure if the sensor is not found or is not of
    /// the requested type.
    /// @tparam T The type of source to get.
    /// @param name The name of the source to get.
    /// @return A `shared_ptr` to the sensor with the requested name and type.
    template <Source T> std::shared_ptr<T> get_source_by_name(const Cfg::SensorName &name) { return lookup<T>(name); }

  private:
    /// @brief Map of sensor pointers by name
    std::map<Cfg::SensorName, std::shared_ptr<Sensor>> sensors;
    /// @brief vector  Dedicated routing list strictly for the SPI1 daisy-chain
    std::vector<std::shared_ptr<BuffEncoder>> encoders;
    /// @brief Pointer for the ICM IMU
    std::shared_ptr<ICM20649> icm_imu = nullptr;
    /// @brief Buff encoders that at least one configured estimator uses
    std::vector<std::shared_ptr<BuffEncoder>> required_encoders;
    /// @brief Whether a configured estimator uses the ICM IMU
    bool icm_required = false;
    /// @brief Index of which buff encoder we are currently reading from
    volatile uint8_t encoder_index = 0;
    /// @brief true if we are currently performing DMA reads on the buff encoders
    volatile bool encoder_isr_in_progress = false;
    /// @brief event responder for handling buff encoder SPI reads and interupts
    EventResponder spi_event;
    /// @brief number of buff encoders in the config
    uint8_t num_encoders;

    /// @brief Pointer to the singleton instance of this class
    static SensorManager *instance;

    /// @brief Get the sensor or source by its name and type. Triggers safety procedure if the sensor is not found or is
    /// not of the requested type.
    /// @tparam T The type of sensor or source to get.
    /// @param name The name of the sensor.
    /// @return A `shared_ptr` to the sensor with the requested name and type.
    template <typename T> std::shared_ptr<T> lookup(const Cfg::SensorName &name) {
        auto it = sensors.find(name);

        if (it == sensors.end()) {
            safety::safety_procedure("SensorManager: failed to get sensor with name %u, sensor not found",
                                     safety::errorSeverity::Error, static_cast<uint32_t>(name));
            return nullptr;
        }

        auto result = std::dynamic_pointer_cast<T>(it->second);

        if (!result) {
            safety::safety_procedure("SensorManager: sensor with name %u found but is not of the requested type",
                                     safety::errorSeverity::Error, static_cast<uint32_t>(name));
        }

        return result;
    }
};
