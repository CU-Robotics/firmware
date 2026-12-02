#pragma once

#include <concepts>
#include <map>
#include <memory>
#include <SPI.h>

#include "sensors/buff_encoder.hpp"
#include "sensors/ICM20649.hpp"
#include "sensors/sensor.hpp"
#include "sensors/source.hpp"
#include "comms/config_data/robot_config.hpp"

#include "utils/safety.hpp"

//EventResponder spi_event;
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
    void init(const Cfg::RobotConfig& config_data, std::unique_ptr<RobotStateArray>* isr_safe_map);

    /// @brief Configure the sensors based on the configuration data
    /// @param config_data The configuration data to use to configure the sensors
    void configure_sensors(const Cfg::RobotConfig &config_data);

    /// @brief Call each sensor's init function
    /// @param isr_safe_map for binding to estimated state
    void initialize_sensors(std::unique_ptr<RobotStateArray>* isr_safe_map);
    
    /// @brief calls IMU's request_read function and start first encoder's dma transfer
	void request_read();

    /// @brief Call each sensor's read function to update their data
    void read();

    /// @brief Block until every buff encoder and ICM that an estimator uses has produced a valid reading.
    /// Never gives up: a sensor that is reseated or recovers lets boot continue without a power cycle.
    /// Logs the names of the sensors still missing every log_interval_ms.
    /// Leaves a new read cycle requested on return, like request_read().
    /// @param log_interval_ms how often to log the sensors still missing
    void wait_for_first_read(uint32_t log_interval_ms = 500);

    /// @brief Check whether any buff encoder or ICM that an estimator uses is stale.
    /// Logs each sensor once when it goes stale and once when it recovers. Call once per loop.
    /// @return true if any sensor an estimator relies on has no recent valid reading
    bool check_required_sensors_stale();
    /// @brief Call each sensor's send_to_comms function to send their data to comms
    void send_to_comms();
    /// @brief Triggers the live dashboard for any supported sensors
    void print_sensors_live();
    /// @brief Interupt Service Routine for buff encoders
    void encoder_isr();
    /// @brief static Wrapper for buff encoder ISR
	/// @param spi_event is required to pass encoder_isr into attach_intterupt();
    static void encoder_isr_wrapper(EventResponderRef spi_event);
    
    /// @brief Get a sensor by its name and type. Will trigger safety procedure if the sensor is not found or is not of the requested type.
    /// @param name The name of the sensor to get
    /// @tparam SensorType The type of the sensor to get, must be derived from the Sensor class
    /// @return A shared pointer to the sensor with the requested name and type
    template<typename SensorType>
    requires std::derived_from<SensorType, Sensor>
    std::shared_ptr<SensorType> get_sensor_by_name(const Cfg::SensorName& name) {
        return lookup<SensorType>(name);
    }

    /// @brief Get a source by its name and type. Will trigger safety procedure if the sensor is not found or is not of the requested type.
    /// @tparam T The type of source to get.
    /// @param name The name of the source to get.
    /// @return A `shared_ptr` to the sensor with the requested name and type.
    template<Source T>
    std::shared_ptr<T> get_source_by_name(const Cfg::SensorName& name) {
        return lookup<T>(name);
    }

private:
    /// @brief Map of sensor pointers by name
	std::map<Cfg::SensorName, std::shared_ptr<Sensor>> sensors;
	/// @brief vector  Dedicated routing list strictly for the SPI1 daisy-chain
	std::vector<std::shared_ptr<BuffEncoder>> encoders;
	/// @brief Pointer for the ICM IMU
	std::shared_ptr<ICM20649> icm_imu = nullptr;
	/// @brief A buff encoder an estimator uses, with whether it was stale at the last check
	struct RequiredEncoder {
		/// @brief The encoder
		std::shared_ptr<BuffEncoder> encoder;
		/// @brief Whether it was stale at the last check, to log changes only
		bool was_stale = false;
	};
	/// @brief Buff encoders that at least one configured estimator uses
	std::vector<RequiredEncoder> required_encoders;
	/// @brief Whether a configured estimator uses the ICM IMU
	bool icm_required = false;
	/// @brief Whether the ICM was stale at the last check, to log changes only
	bool icm_was_stale = false;

	/// @brief Record which buff encoders and ICM the configured estimators use
	/// @param config_data The robot configuration
	void find_required_sensors(const Cfg::RobotConfig& config_data);

	/// @brief Log the names of the required sensors that have not produced a valid reading yet
	void log_sensors_without_reading();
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

    /// @brief Get the sensor or source by its name and type. Triggers safety procedure if the sensor is not found or is not of the requested type.
    /// @tparam T The type of sensor or source to get.
    /// @param name The name of the sensor.
    /// @return A `shared_ptr` to the sensor with the requested name and type.
    template<typename T>
    std::shared_ptr<T> lookup(const Cfg::SensorName& name) {
        auto it = sensors.find(name);

        if (it == sensors.end()) {
            safety::safety_procedure("SensorManager: failed to get sensor with name %u, sensor not found", static_cast<uint32_t>(name));
        }

        auto result = std::dynamic_pointer_cast<T>(it->second);

        if (!result) {
            safety::safety_procedure("SensorManager: sensor with name %u found but is not of the requested type", static_cast<uint32_t>(name));
        }

        return result;
    }

};
