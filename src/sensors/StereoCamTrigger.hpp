#pragma once

#include "comms/data/stereo_cam_trigger_data.hpp"
#include "controls/robot_state_array.hpp"
#include "sensors/sensor.hpp"
#include <Arduino.h>
#include <avr/interrupt.h>

/// @brief class to manage triggering synchronized exposures for dual USB cameras
class StereoCamTrigger : public Sensor {
  private:
    /// @brief Configuration for stereo cam trigger
    const Cfg::StereoCamTrigger &config;

    /// @brief data to be sent to comms. Written by the timer ISR; copy it with interrupts disabled.
    StereoCamTriggerData comms_data;
    /// @brief local estimated state map for interrupt safe data transfer
    static RobotStateArray *estimated_state_map_interrupt_safe;

    /// @brief Teensyduino timer instance used to maintain signal
    IntervalTimer timer;

    /// @brief boolean indicating whether the signal has been stopped or not
    bool stopped = true;

    /// @brief micros per frame
    int mpf = 0;

    /// @brief timestamp of the last time an exposure was triggered (last time signal was set to HIGH)
    volatile uint32_t latest_exposure_timestamp = 0;

    /// @brief the number of frames that have been triggered since the last counter reset. Only the timer ISR changes
    /// it while the timer is running.
    volatile int counter = -1;

    /// @brief set by read() to ask the timer ISR to send the counter reset pulse in place of its next frame trigger
    volatile bool counter_sync_requested = false;

    /// @brief callback to pass to timer to trigger an exposure (or a pending counter reset) and record the state
    void track_exposures();

    /// @brief drive two pins HIGH for the configured pulse width, then LOW
    /// @param pin_a the first pin to pulse
    /// @param pin_b the second pin to pulse
    void pulse(uint32_t pin_a, uint32_t pin_b) const;

    /// @brief pulse line 2 on both cameras to reset their frame counters and reset ours to match
    void sync_counters();

  public:
    /// @brief constructor for StereoCamTrigger
    /// @param config configuration data for the stereo cam trigger
    StereoCamTrigger(const Cfg::StereoCamTrigger &config);

    /// @brief initialize trigger manager by starting the interval timer
    void init() override;

    /// @brief Bind the interrupt-safe estimated state map used by the exposure ISR.
    /// @param safe_map Interrupt-safe estimated state map owned by HelloRobot.
    void provide_isr_map(RobotStateArray &safe_map) override;

    /// @brief Hands pending counter sync requests from Hive to the timer ISR
    void read() override;

    /// @brief Send exposure timestamp and estimated state at exposure to comms
    void send_to_comms() const override;

    /// @brief Prints a formatted dashboard of the camera trigger state
    void print_live_data() override;

    /// @brief start interval timer. Begins sending trigger signal to cameras via timer interrupt
    /// @param res the desired resolution (or interval size) of the timer interrupt in micros
    void start(int res);

    /// @brief stop interval timer. Can start again by calling start()
    void stop();
};
