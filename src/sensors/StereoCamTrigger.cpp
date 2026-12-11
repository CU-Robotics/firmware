#include "StereoCamTrigger.hpp"
#include "comms/data/sendable.hpp"
#include "sensors/transmitter/transmitter_utils.hpp"
#include "utils/system_log.hpp"
#include <core_pins.h>

RobotStateArray *StereoCamTrigger::estimated_state_map_interrupt_safe = nullptr;

StereoCamTrigger::StereoCamTrigger(const Cfg::StereoCamTrigger &config)
    : Sensor(), config(config), comms_data(config.camera_trigger_name) {}

void StereoCamTrigger::pulse(uint32_t pin_a, uint32_t pin_b) const {
    digitalWrite(pin_a, HIGH);
    digitalWrite(pin_b, HIGH);

    delayMicroseconds(config.trigger_pulse_width);

    digitalWrite(pin_a, LOW);
    digitalWrite(pin_b, LOW);
}

void StereoCamTrigger::sync_counters() {
    pulse(config.camera_1_line_2_pin, config.camera_2_line_2_pin);
    // the next frame trigger is frame 0
    counter = -1;
}

void StereoCamTrigger::track_exposures() {
    if (counter_sync_requested) {
        // Reset in place of this frame's trigger. Doing it here means no trigger can land between the cameras'
        // counter reset and ours, which would leave frame_count off by one from the cameras' counters for good.
        sync_counters();
        counter_sync_requested = false;
        return;
    }

    latest_exposure_timestamp = micros();
    pulse(config.digital_trigger_pin_1, config.digital_trigger_pin_2);

    counter += 1;

    if (estimated_state_map_interrupt_safe != nullptr) {
        // copy the estimated state map to the local estimated state map
        estimated_state_map_interrupt_safe->fill_state_array(comms_data.state);
    }
    comms_data.frame_count = counter;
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
    HardwareStereoSyncControl &stereo_control = Comms::comms_layer.get_hive_data().stereo_control;
    if (!stereo_control.counter_sync_pending) {
        return;
    }
    stereo_control.counter_sync_pending = false;

    if (stopped) {
        // no ISR to race with
        sync_counters();
    } else {
        // the timer ISR does the reset on its next tick so it can't interleave with a frame trigger
        counter_sync_requested = true;
    }

    SystemLog.info(Subsystem::SENSORS, "counter reset on line 2 pins %u, %u requested\n", config.camera_1_line_2_pin,
                   config.camera_2_line_2_pin);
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
