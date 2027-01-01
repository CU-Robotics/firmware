#include "hello_robot.hpp"
#include <wiring.h>

#ifdef PROFILER
Profiler prof;
#endif

void HelloRobot::init() {
    crash_report();
    // Execute setup functions
    pinMode(LED_BUILTIN, OUTPUT);

    Comms::comms_layer.init();

    // Configure the robot from comms data, which is filled on Hive.
    Serial.println("Configuring...");

    Comms::comms_layer.configure();

    const Cfg::RobotConfig &config = Comms::comms_layer.get_hive_data().config;

    Serial.println("Configured!");
    Serial.printf("transmitter type: %d\n", static_cast<int>(config.transmitter.transmitter_type));

    control_loop.emplace(config.states);

    can.init(config.motors);

    safety::register_safety_function([&]() { can.zero_all_motors(); });

    ref.init();
    transmitter_manager.init(config.transmitter);

    // must exist before sensors are initialized: the stereo cam trigger ISR reads it
    estimated_state_array_interrupt_safe = std::make_unique<RobotStateArray>(config.states);

    // initialize sensors
    sensor_manager.init(config, *estimated_state_array_interrupt_safe);
    // Begin cycle of reading sensor data
    sensor_manager.request_read();

    control_loop->init(config, sensor_manager, can, ref.ref_data);

    hive_state_array_offset.emplace(config.states); // Hive offset state

    cli.init(transmitter_manager, sensor_manager, control_loop->estimates(), control_loop->targets(), loopc);
    // start the main loop watchdog
    watchdog.start();
}

void HelloRobot::run() {
    Serial.println("Entering main loop...\n");
    // Main loop
    while (true) {
        // start main loop time timer
        stall_timer.start();

#ifdef PROFILER

        prof.begin("Telemetry");
        read_telemetry();
        prof.end("Telemetry");

        prof.begin("Behaviors");
        process_behaviors();
        prof.end("Behaviors");

        prof.begin("Controls");
        update_controls();
        prof.end("Controls");
        prof.begin("Comms");
        update_comms();
        prof.end("Comms");
        prof.begin("Safety");
        check_safety();
        prof.end("Safety");

        prof.begin("CLI");
        cli.process();
        prof.end("CLI");
#else
        read_telemetry();
        process_behaviors();
        update_controls();
        update_comms();
        check_safety();
        cli.process();
#endif
        loop_timing();
    }
}

void HelloRobot::crash_report() {
    // over Serial in the future, we'll send this directly over comms
    if (CrashReport) {
        while (1) {
            Serial.println(CrashReport);
            Serial.println("\nReflash to clear CrashReport (and also please "
                           "fix why it crashed)");
            delay(1000);
        }
    }
}
void HelloRobot::read_telemetry() {
    // read sensors and send to comms
    // this happens in one function call
    sensor_manager.read();
    sensor_manager.send_to_comms();

    // read CAN and send motor states to comms
    can.read();
    can.send_to_comms();

    // read ref and send to comms
    ref.read();
    ref.send_to_comms();

    // read transmitter and send to comms
    transmitter_manager.read();
    transmitter_manager.send_to_comms();

    // Begin Sensor DMA transfer for next loop
    sensor_manager.request_read();
}
void HelloRobot::process_behaviors() {
    // manual controls on firmware
    transmitter_manager.manual_controls(control_loop->estimates(), control_loop->targets(),
                                        control_loop->motors_armed(), control_loop->feed(), control_loop->last_feed());

    // check if we want to use hive controls instead
    if (transmitter_manager.is_hive_mode()) {
        control_loop->set_hive_targets(Comms::comms_layer.get_hive_data().target_state_data.state);
    }

    // override temp state if needed. Dont override in teensy mode so the sentry doesnt move during inspection
    if (Comms::comms_layer.get_hive_data().override_state_data.active && !(transmitter_manager.is_teensy_mode())) {
        // clear the request
        Comms::comms_layer.get_hive_data().override_state_data.active = false;

        SystemLog.info(Subsystem::GENERAL, "Overriding state with hive state\n");
        hive_state_array_offset->from_comms_packet(Comms::comms_layer.get_hive_data().override_state_data.state);

        control_loop->override_estimates(*hive_state_array_offset);
    }
}
void HelloRobot::update_controls() {
    // stamp the estimate before it's made, since that's closest to when the sensors were read
    estimated_state_time = Comms::comms_layer.ptp_time();

    // step estimates and construct estimated state
    control_loop->update_estimates();

    noInterrupts();
    *estimated_state_array_interrupt_safe = control_loop->estimates();
    interrupts();

    // govern the references and generate motor outputs from controls
    ControlInputs inputs;
    inputs.hive_mode = transmitter_manager.is_hive_mode();
    inputs.teensy_mode = transmitter_manager.is_teensy_mode();
    inputs.mode_changed = transmitter_manager.mode_changed();
    inputs.fast_mode = transmitter_manager.is_fast_mode_active();
    control_loop->update_controls(inputs);
}
void HelloRobot::update_comms() {
    control_loop->targets().send_to_comms<TargetState>();
    control_loop->references().send_to_comms<ReferenceState>();
    control_loop->estimates().send_to_comms<EstimatedState>(estimated_state_time);
    Comms::Sendable<ConfigurationStatusData> config_status_sendable;
    config_status_sendable.data.is_configured = Comms::comms_layer.is_configured() ? 1 : 0;
    config_status_sendable.send_to_comms();

    if (false) { // Tests roundtrip comms latency. also needs to be set to true in hive.
        Comms::Sendable<TestLatencyData> latency_data;
        latency_data.data.current_time = micros();
        latency_data.data.time_since_last_received =
            micros() - Comms::comms_layer.get_hive_data().latency_data.current_time;
        latency_data.send_to_comms();
    }

    Comms::comms_layer.run();
}

void HelloRobot::check_safety() {
    float loop_dt = 0.0f;
    bool is_slow_loop = check_slow_loop(loop_dt);

    uint16_t previous_reasons = control_loop->safety().active_reasons();

    SafetyInputs inputs;
    inputs.pre_flight_flags = transmitter_manager.pre_flight_check();
    inputs.transmitter_safety = transmitter_manager.is_safety_mode();
    inputs.configured = Comms::comms_layer.is_configured();
    inputs.slow_loop = is_slow_loop;
    inputs.gimbal_power = ref.ref_data.robot_performance.gimbal_power_active;

    // when disarmed, this has already zeroed the motors
    if (control_loop->check_safety(inputs)) {
        can.write();
    }

    uint16_t reasons = control_loop->safety().active_reasons();
    if (is_slow_loop) {
        SystemLog.error(Subsystem::GENERAL, "Slow loop with dt: %f, consecutive slow loops: %d\n", loop_dt,
                        consecutive_slow_loops);
    }

    if (reasons != previous_reasons) {
        char reason_str[SafetyState::REASON_STR_LEN];
        SafetyState::reasons_to_string(reasons, reason_str, sizeof(reason_str));
        SystemLog.info(Subsystem::GENERAL, "Safety mode %s: %s\n", reasons ? "ON" : "OFF", reason_str);
    }
}

bool HelloRobot::check_slow_loop(float &loop_dt) {
    loop_dt = stall_timer.delta();
    if (loop_dt <= SLOW_LOOP_THRESHOLD_S) {
        consecutive_slow_loops = 0;
        return false;
    }

    consecutive_slow_loops++;

    if (consecutive_slow_loops > MAX_CONSECUTIVE_SLOW_LOOPS) {
        can.zero_all_motors();
        // reset_teensy never returns, so this path has to log for itself
        SystemLog.error(Subsystem::GENERAL, "Slow loop with dt: %f, consecutive slow loops: %d\n", loop_dt,
                        consecutive_slow_loops);
        SystemLog.error("Kowabunga bitches\n");
        reset_teensy();
    }
    return true;
}

void HelloRobot::loop_timing() {
    // print loopc every second to verify it is still alive
    if (loopc % 1000 == 0) {
        // Serial.println(loopc);
    }
    // LED heartbeat -- linked to loop count to reveal slowdowns and
    // freezes.
    loopc % (int)(1E3 / float(HEARTBEAT_FREQ)) < (int)(1E3 / float(5 * HEARTBEAT_FREQ)) ? digitalWrite(13, HIGH)
                                                                                        : digitalWrite(13, LOW);
    loopc++;

    // feed the watchdog to keep the loop running
    watchdog.feed();

    // Keep the loop running at the desired rate
    loop_timer.delay_micros((int)(1E6 / (float)(LOOP_FREQ)));
}
