#include "StereoCamTrigger.hpp"
#include "comms/data/sendable.hpp"
#include "sensors/transmitter/transmitter_utils.hpp"
#include "utils/system_log.hpp"
#include <core_pins.h>

RobotStateArray *StereoCamTrigger::estimated_state_map_interrupt_safe = nullptr;

StereoCamTrigger::StereoCamTrigger(const Cfg::StereoCamTrigger &config)
    : Sensor(), config(config), comms_data(config.camera_trigger_name) {}

void StereoCamTrigger::track_exposures() {
    // read the time first, since the cameras are triggered by the rising edge
    const uint64_t trigger_time = Comms::comms_layer.ptp_time_ns();

    // generate HIGH pulse with given width to create square wave
    digitalWrite(config.digital_trigger_pin_1, HIGH);
    digitalWrite(config.digital_trigger_pin_2, HIGH);

    delayMicroseconds(config.trigger_pulse_width);

    digitalWrite(config.digital_trigger_pin_1, LOW);
    digitalWrite(config.digital_trigger_pin_2, LOW);

    counter += 1;

    if (estimated_state_map_interrupt_safe != nullptr) {
        // copy the estimated state map to the local estimated state map
        estimated_state_map_interrupt_safe->fill_state_array(comms_data.state);
        comms_data.frame_count = counter;
        comms_data.ptp_time_ns = trigger_time;
    }
}

void StereoCamTrigger::start(int res) {
    if (stopped) {
        // if the timer is stopped, start it again with the track_exposures callback
        timer.begin([this] { track_exposures(); }, res);
        stopped = false;
    }
}

void StereoCamTrigger::stop() {
    if (!stopped) {
        // if the timer is running, stop it
        timer.end();
        stopped = true;
    }
}

void StereoCamTrigger::init() {
    // configure GPIO pin for sending output signal
    pinMode(config.digital_trigger_pin_1, OUTPUT);
    pinMode(config.digital_trigger_pin_2, OUTPUT);

    pinMode(config.camera_1_line_1_pin, OUTPUT);
    pinMode(config.camera_2_line_1_pin, OUTPUT);
    pinMode(config.camera_1_line_2_pin, OUTPUT);
    pinMode(config.camera_2_line_2_pin, OUTPUT);

    // determine timer resolution from FPS
    float spf = 1.0 / float(config.fps); // seconds per frame
    mpf = 1.0e+6 * spf;                  // micros per frame

    start(mpf);
}

void StereoCamTrigger::provide_isr_map(RobotStateArray &safe_map) { estimated_state_map_interrupt_safe = &safe_map; }

void StereoCamTrigger::read() {
    if (Comms::comms_layer.get_hive_data().stereo_control.counter_sync_pending) {
        digitalWrite(config.camera_1_line_2_pin, HIGH);
        digitalWrite(config.camera_2_line_2_pin, HIGH);

        delayMicroseconds(config.trigger_pulse_width);

        digitalWrite(config.camera_1_line_2_pin, LOW);
        digitalWrite(config.camera_2_line_2_pin, LOW);

        counter = -1;

        SystemLog.info(Subsystem::SENSORS, "counter reset pin: %u triggered\n", config.camera_1_line_2_pin);
        Comms::comms_layer.get_hive_data().stereo_control.counter_sync_pending = false;
    }
}

void StereoCamTrigger::send_to_comms() const {
    Comms::Sendable<StereoCamTriggerData> sendable;

    noInterrupts();
    sendable.data = comms_data;
    interrupts();
    sendable.send_to_comms();
}

void StereoCamTrigger::print_live_data() {
    Serial.printf(" [Stereo Cam]     Status: %s | Last Exposure (us): %u\n", stopped ? "STOPPED" : "RUNNING",
                  latest_exposure_timestamp);
}
