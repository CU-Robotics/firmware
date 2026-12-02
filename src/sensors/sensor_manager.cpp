#include "sensor_manager.hpp"
#include "utils/system_log.hpp"

#include "sensors/rev_encoder.hpp"

#include "sensors/LSM6DSOX.hpp"

#include "sensors/d200.hpp"
#include "sensors/limit_switch.hpp"
#include "sensors/StereoCamTrigger.hpp"

SensorManager* SensorManager::instance = nullptr;

SensorManager::SensorManager() {}

SensorManager::~SensorManager() {
    Serial.println("Ending SPI");
    SPI.end();
	SPI1.end();
    Serial.println("SPI Ended");
}

void SensorManager::init(const Cfg::RobotConfig& config_data, std::unique_ptr<RobotStateArray>* isr_safe_map) {
    instance = this;
    // Put all chip selects high
    for (const auto& enc : config_data.buff_encoders) {
        pinMode(enc.spi_cs, OUTPUT);
        digitalWrite(enc.spi_cs, HIGH);
    }
    for (const auto& imu : config_data.icm_imus) {
        pinMode(imu.spi_cs, OUTPUT);
        digitalWrite(imu.spi_cs, HIGH);
    }
    if (!config_data.icm_imus.empty()) {
		const auto& imu = config_data.icm_imus[0];
		SPI1.setMISO(imu.spi_miso);
		SPI1.setMOSI(imu.spi_mosi);
		SPI1.setSCK(imu.spi_sck);
	} else {
		SystemLog.error(Subsystem::SENSORS, "No ICM IMUs configured; SPI1 pins not set\n");
	}
    // start SPI
    Serial.println("Starting SPI");
    SPI.begin();
	SPI1.begin();
	Serial.println("SPI Started");
	// Attach Interupt for buff encoders
	spi_event.attachInterrupt(&encoder_isr_wrapper);

    configure_sensors(config_data);

	num_encoders = encoders.size();
    find_required_sensors(config_data);
    initialize_sensors(isr_safe_map);
}

void SensorManager::find_required_sensors(const Cfg::RobotConfig& config_data) {
    auto is_used = [&config_data](Cfg::SensorName name) {
        for (const auto& estimator : config_data.estimators) {
            for (const auto& used : estimator.generic_sensor_uses_to_names) {
                if (used == name) return true;
            }
        }
        return false;
    };

    for (const auto& encoder : encoders) {
        if (is_used(encoder->get_name())) {
            required_encoders.push_back({encoder, false});
        }
    }
    icm_required = icm_imu != nullptr && is_used(icm_imu->get_name());
}

void SensorManager::configure_sensors(const Cfg::RobotConfig& config_data) {
    for (const auto &buff_encoder_config : config_data.buff_encoders) {
        auto encoder_ptr = std::make_shared<BuffEncoder>(buff_encoder_config);

        encoder_ptr->bind_dma_flag(&encoder_isr_in_progress);
		
        sensors.emplace(buff_encoder_config.encoder_name, encoder_ptr);
        
        // Add to the dedicated ISR routing list
        encoders.push_back(encoder_ptr);
    }

    for (const auto& rev_encoder_config : config_data.rev_encoders) {
        sensors.emplace(rev_encoder_config.encoder_name, std::make_shared<RevEncoder>(rev_encoder_config));
    }
    if (config_data.icm_imus.size() > 1) {
        // Note the ICM IMU non-blocking logic is only capable of working with 1 IMU on the same spi bus
        // If another ICM IMU is added it will need to be daisy chained like the buff encoders or put on a seperate spi bus
		safety::safety_procedure("SensorManager only supports a single ICM20649 IMU.");
	}
    for (const auto &icm_config : config_data.icm_imus) {
        Serial.printf("Configuring ICM20649 with name %u\n", static_cast<uint32_t>(icm_config.imu_name));
		auto imu_ptr = std::make_shared<ICM20649>(icm_config);
        sensors.emplace(icm_config.imu_name, imu_ptr);
		icm_imu = imu_ptr;
    }

    for (const auto& lsm_config : config_data.lsm_imus) {
        sensors.emplace(lsm_config.imu_name, std::make_shared<LSM6DSOX>(lsm_config));
    }

    for (const auto& d200_lidar_config : config_data.d200_lidars) {
        sensors.emplace(d200_lidar_config.lidar_name, std::make_shared<D200LD14P>(d200_lidar_config));
    }

    for (const auto& limit_switch_config : config_data.limit_switches) {
        sensors.emplace(limit_switch_config.switch_name, std::make_shared<LimitSwitch>(limit_switch_config));
    }

    for (const auto& stereo_cam_trigger_config : config_data.stereo_cam_triggers) {
        sensors.emplace(stereo_cam_trigger_config.camera_trigger_name, std::make_shared<StereoCamTrigger>(stereo_cam_trigger_config));
    }
}

void SensorManager::initialize_sensors(std::unique_ptr<RobotStateArray>* isr_safe_map){
    for (auto &[sensor_name, sensor] : sensors) {
        sensor->provide_isr_map(isr_safe_map);
        sensor->init();
    }
}
void SensorManager::request_read() {
	if (icm_imu != nullptr) {
        icm_imu->request_read();
	}
	if (!encoder_isr_in_progress && !encoders.empty()) {
        encoder_isr_in_progress = true;
        encoder_index = 0;
        // start transfering data on first encoder
        encoders[0]->isr_start_transfer(spi_event); 
    }
}
void SensorManager::read() {
    for(auto& [sensor_name, sensor] : sensors) {
        sensor->read();
    }
}

void SensorManager::wait_for_first_read(uint32_t log_interval_ms) {
    auto all_valid = [this]() {
        for (const auto& required : required_encoders) {
            if (!required.encoder->has_valid_reading()) return false;
        }
        return !icm_required || icm_imu->has_valid_reading();
    };

    uint32_t last_log = millis();
    while (true) {
        request_read();
        // let the encoder DMA chain and the ICM transfer finish before parsing
        uint32_t chain_start = micros();
        while (encoder_isr_in_progress && micros() - chain_start < 5000) {
            yield();
        }
        delayMicroseconds(200);
        // Only parse the sensors being waited on. read() would also run sensors
        // with side effects, like StereoCamTrigger firing pulses and consuming
        // Hive commands, before the main loop starts.
        for (const auto& encoder : encoders) {
            encoder->read();
        }
        if (icm_imu != nullptr) {
            icm_imu->read();
        }

        if (all_valid()) {
            request_read();
            return;
        }
        if (millis() - last_log >= log_interval_ms) {
            last_log = millis();
            log_sensors_without_reading();
        }
        delay(1);
    }
}

void SensorManager::log_sensors_without_reading() {
    for (const auto& required : required_encoders) {
        if (!required.encoder->has_valid_reading()) {
            SystemLog.error(Subsystem::SENSORS, "Waiting for a valid reading from buff encoder %u (CS pin %u)\n",
                static_cast<uint32_t>(required.encoder->get_name()), required.encoder->get_cs_pin());
        }
    }
    if (icm_required && !icm_imu->has_valid_reading()) {
        SystemLog.error(Subsystem::SENSORS, "Waiting for a valid reading from ICM IMU %u\n",
            static_cast<uint32_t>(icm_imu->get_name()));
    }
}

bool SensorManager::check_required_sensors_stale() {
    bool any_stale = false;
    for (auto& required : required_encoders) {
        bool stale = required.encoder->is_stale();
        if (stale != required.was_stale) {
            if (stale) {
                SystemLog.error(Subsystem::SENSORS, "Buff encoder %u (CS pin %u) stopped giving valid readings, disarming\n",
                    static_cast<uint32_t>(required.encoder->get_name()), required.encoder->get_cs_pin());
            } else {
                SystemLog.info(Subsystem::SENSORS, "Buff encoder %u (CS pin %u) readings recovered\n",
                    static_cast<uint32_t>(required.encoder->get_name()), required.encoder->get_cs_pin());
            }
            required.was_stale = stale;
        }
        any_stale |= stale;
    }
    if (icm_required) {
        bool stale = icm_imu->is_stale();
        if (stale != icm_was_stale) {
            if (stale) {
                SystemLog.error(Subsystem::SENSORS, "ICM IMU %u stopped giving valid readings, disarming\n",
                    static_cast<uint32_t>(icm_imu->get_name()));
            } else {
                SystemLog.info(Subsystem::SENSORS, "ICM IMU %u readings recovered\n",
                    static_cast<uint32_t>(icm_imu->get_name()));
            }
            icm_was_stale = stale;
        }
        any_stale |= stale;
    }
    return any_stale;
}

void SensorManager::send_to_comms() {
    for(auto& [sensor_name, sensor] : sensors) {
        sensor->send_to_comms();
    }
}

void SensorManager::print_sensors_live() {
    for(auto& [sensor_name, sensor] : sensors) {
        sensor->print_live_data(); 
    }
}

void SensorManager::encoder_isr() {
    // Tell the active encoder to clean up its own private variables
    encoders[encoder_index]->isr_stop_transfer(spi_event);

    encoder_index = encoder_index + 1;

    // Tell the next encoder to start using its own private variables
    if (encoder_index < num_encoders) {
        encoders[encoder_index]->isr_start_transfer(spi_event);
    } else {
		encoder_isr_in_progress = false;
    }
	
}
void SensorManager::encoder_isr_wrapper(EventResponderRef spi_event) {
    if (instance != nullptr) {
        // Route the execution back into the specific object instance
        instance->encoder_isr();
    }
}
