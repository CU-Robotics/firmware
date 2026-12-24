#pragma once
#include <Arduino.h>
#include <optional>

#include "comms/comms_layer.hpp"
#include "controls/control_loop.hpp"
#include "controls/state.hpp"
#include "git_info.h"
#include "sensors/can/can_manager.hpp"
#include "sensors/can/flexcan_bus.hpp"

#include "comms/config_data/state.hpp"
#include "controls/robot_state_array.hpp"
#include "sensors/buff_encoder.hpp"
#include "utils/boot_splash.hpp"
#include "utils/safety.hpp"
#include "utils/safety_state.hpp"

#include "sensors/d200.hpp"
#include "sensors/transmitter/transmitter_manager.hpp"
#include "sensors/transmitter/transmitter_utils.hpp"

#include "sensors/RefSystem.hpp"

#include "sensors/StereoCamTrigger.hpp"

#include "sensors/sensor_manager.hpp"
#include "utils/profiler.hpp"
#include "utils/robot_cli.hpp"
#include "utils/system_log.hpp"
#include <TeensyDebug.h>
#include <wiring.h>

#include "comms/data/hive_data.hpp"
#include "comms/data/robot_state_data.hpp"
#include "comms/data/sendable.hpp"
#include "utils/timing.hpp"
#include "utils/watchdog.hpp"

extern "C" void reset_teensy(void);

// Loop constants
#define LOOP_FREQ 1000
#define HEARTBEAT_FREQ 2

// Safety constants
/// @brief A loop longer than this (twice the nominal period) is considered slow and disarms the motors.
constexpr float SLOW_LOOP_THRESHOLD_S = 2.0f / LOOP_FREQ;
/// @brief Consecutive slow loops tolerated before the Teensy is reset.
constexpr int MAX_CONSECUTIVE_SLOW_LOOPS = 11;

#ifdef PROFILER
extern Profiler prof;
#endif

/// @brief Coordinates all hardware, networking, and control systems.
class HelloRobot {
  private:
    // ==========================================
    // MANAGERS & HARDWARE INTERFACES
    // ==========================================

    /// @brief The Teensy's CAN busses. HelloRobot must be static for these, see FlexCanBusses.
    FlexCanBusses can_busses;

    /// @brief Manages all CAN bus read/write operations and motor command queues.
    CANManager can{can_busses.busses()};

    /// @brief Manages the ET16S/DR16 radio transmitters
    TransmitterManager transmitter_manager;

    /// @brief Handles initialization and polling for all connected I2C/SPI sensors.
    SensorManager sensor_manager;

    /// @brief Everything from sensors and targets to motor commands. A simulation runs this same class.
    std::optional<ControlLoop> control_loop;

    /// @brief Manages the command line interface
    RobotCLI cli;

    /// @brief Hardware watchdog that resets the Teensy if the loop hangs.
    Watchdog watchdog;

    // ==========================================
    // SYSTEM TIMERS & COUNTERS
    // ==========================================

    /// @brief Timer used to strictly regulate the loop to LOOP_FREQ.
    Timer loop_timer;

    /// @brief Timer used to detect stall conditions and compute delta-time (dt).
    Timer stall_timer;

    /// @brief Absolute count of executed loops since boot. Used for heartbeat math.
    uint32_t loopc = 0;

    /// @brief Counts consecutive slow loops to trigger a hard reset if the system locks.
    int consecutive_slow_loops = 0;

    // ==========================================
    // STATE ARRAYS
    // ==========================================

    /// @brief Interrupt safe estimated state array
    std::unique_ptr<RobotStateArray> estimated_state_array_interrupt_safe;

    /// @brief Hive offset state
    std::optional<RobotStateArray> hive_state_array_offset;

    // ==========================================
    // Major Loop functions
    // ==========================================
    /// @brief check to see if there is a crash report, and if so, print it repeatedly
    void crash_report();

    /// @brief Reads data from CAN, RefSystem, Transmitter, and Sensors.
    void read_telemetry();

    /// @brief Processes manual inputs, hive modes, and state overrides.
    void process_behaviors();

    /// @brief Steps estimators, governors, and controllers to generate motor targets.
    void update_controls();

    /// @brief Handles all comms data transfers
    void update_comms();

    /// @brief Checks loop timing/safety constraints and writes to the CAN bus.
    void check_safety();

    /// @brief Measures loop time and resets the Teensy after too many consecutive slow loops.
    /// @param loop_dt Set to the measured loop time in seconds
    /// @return true if this loop was slow
    /// @note Reporting is left to check_safety so logging can't delay disarming the motors.
    bool check_slow_loop(float &loop_dt);

    /// @brief LED hearbeat, feeds the watchdog, and ensures consistent loop time.
    void loop_timing();

  public:
    /**
     * @brief Bootstraps the robot's architecture.
     * * Downloads the active configuration from the Hive data layer and uses it
     * to instantiate the state arrays, reference governor, and hardware managers.
     */
    void init();

    /// @brief Begins the main loop.
    void run();
};
