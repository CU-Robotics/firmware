#pragma once
#include "motor.hpp"

// Torque constants are output-side (they already include the gear ratio), max speeds are RPM at the output.
// Rated currents are what our motors' drivers are configured with (config 0x01, set over CAN, not in the repo). The
// driver silently ignores torque commands above rated current * Kt: a GIM4310 (17.3 Nm) didn't move at 20.16 Nm and a
// GIM3505 (1.04 Nm) didn't move at 1.27 Nm, so commands are clamped below that

// GIM3505
constexpr float GIM3505_TORQUE_CONSTANT = 0.52f; // Nm/A
constexpr float GIM3505_GEAR_RATIO = 8.0f;       // 8:1
constexpr float GIM3505_MAX_TORQUE = 1.27f;      // Nm
constexpr float GIM3505_MAX_SPEED = 225.0f;      // RPM
constexpr float GIM3505_RATED_CURRENT = 2.0f;    // A, the rated current set in our motor's driver config

// GIM4310
constexpr float GIM4310_TORQUE_CONSTANT = 3.46f; // Nm/A
constexpr float GIM4310_GEAR_RATIO = 36.0f;      // 36:1
constexpr float GIM4310_MAX_TORQUE = 20.16f;     // Nm
constexpr float GIM4310_MAX_SPEED = 63.0f;       // RPM
constexpr float GIM4310_RATED_CURRENT = 5.0f;    // A, the rated current set in our motor's driver config

// GIM8108
constexpr float GIM8108_TORQUE_CONSTANT = 1.83f; // Nm/A
constexpr float GIM8108_GEAR_RATIO = 9.0f;       // 9:1
constexpr float GIM8108_MAX_TORQUE = 27.38f;     // Nm
constexpr float GIM8108_MAX_SPEED = 242.0f;      // RPM
constexpr float GIM8108_RATED_CURRENT = 30.0f;   // A, the rated current set in our motor's driver config

/// @brief Motor driver for Steadywin GIM motors that use Steadywin's GIM CAN protocol (GIM3505, GIM4310, GIM8108)
/// @note The GIM6010 uses an SDC104 controller with a different (ODrive based) protocol, see SDC104.hpp
/// @note Verified on a GIM3505-8, GIM4310-36 and GIM8108-9. The GIM8108's docs mention an SDC103, but ours speaks
/// this GIM protocol
/// @note GIM8108 docs (SDC103): https://steadywin.cn/en/pd.jsp?id=15&fromColId=0#_pp=0_752_3
/// @note GIM4310 docs         : https://steadywin.cn/en/pd.jsp?id=11&fromColId=0#_pp=0_752_3
/// @note GIM3505 docs         : https://steadywin.cn/en/pd.jsp?id=130&fromColId=0#_pp=0_752_3
/// @note motor driver protocol: https://14180476.s21i.faiusr.com/61/ABUIABA9GAAgqPvVqgYo-uLA7Ac.pdf?v=1708485774
class GIM : public Motor {
  public:
    /// @brief Deleted default constructor, must explicitly construct this object. Incomplete objects are not allowed
    GIM() = delete;

    /// @brief Main constructor. Defines the controller type, global ID, id, and can bus
    /// @param motor_config The configuration for this motor, including its controller type, physical bus and id, motor
    /// type, and motor name.
    GIM(const Cfg::Motor &motor_config) : Motor(motor_config) {
        // GIM frames use the bare CAN ID, both directions
        m_base_id = 0;

        switch (motor_config.motor_type) {
        case Cfg::MotorType::GIM3505: {
            m_torque_constant = GIM3505_TORQUE_CONSTANT;
            m_gear_ratio = GIM3505_GEAR_RATIO;
            m_max_torque = GIM3505_MAX_TORQUE;
            m_rated_current = GIM3505_RATED_CURRENT;
            m_max_speed = GIM3505_MAX_SPEED;
            break;
        }
        case Cfg::MotorType::GIM4310: {
            m_torque_constant = GIM4310_TORQUE_CONSTANT;
            m_gear_ratio = GIM4310_GEAR_RATIO;
            m_max_torque = GIM4310_MAX_TORQUE;
            m_rated_current = GIM4310_RATED_CURRENT;
            m_max_speed = GIM4310_MAX_SPEED;
            break;
        }
        case Cfg::MotorType::GIM8108: {
            m_torque_constant = GIM8108_TORQUE_CONSTANT;
            m_gear_ratio = GIM8108_GEAR_RATIO;
            m_max_torque = GIM8108_MAX_TORQUE;
            m_rated_current = GIM8108_RATED_CURRENT;
            m_max_speed = GIM8108_MAX_SPEED;
            break;
        }
        default: {
            Serial.printf("GIM motor type not recognized: %d\n", motor_config.motor_type);
            break;
        }
        }
    }

    /// @brief Destructor, does nothing
    ~GIM() override {}

  public:
    /// @brief Initialize the motor by verifying it is on
    void init() override;

    /// @brief Common read command. Parses the status in torque/speed control replies
    /// @param msg The message buffer to fill data into
    /// @return 0 if the message is not for this motor, 1 otherwise
    /// @note m_state.position is the raw 16 bit position count, like the other drivers' encoder counts. Use
    /// get_position_rad() for radians
    int read(CAN_message_t &msg) override;

    /// @brief Common write command. This fills the given message if successful. This is used to compile data to be sent
    /// over the CAN line
    /// @param msg The message buffer to fill data into
    /// @return The index in the buffer where the motor data was written. The MG8016E-i6 driver will always write 8
    /// bytes so this will always return 0
    /// @note Does not issue a CAN command over the bus
    /// @note Return value is mostly useless for this motor, it will always be 0
    int write(CAN_message_t &msg) const override;

    /// @brief Zero the motor. This is a safety function to ensure the motor is not actively driving
    /// @note Does not issue a CAN command over the bus
    void zero_motor() override;

    /// @brief Write the motor's torque
    /// @param torque Torque from -1.0f to 1.0f. This gets clamped into this range and then scaled to the motor type's
    /// max torque.
    void execute_motor_torque_command(float torque) override;

    /// @brief Write the motor's speed
    /// @param speed Speed from -1.0f to 1.0f. This gets clamped into this range and then scaled to the individual motor
    /// type's max speed.
    void write_motor_speed(float speed);

    /// @brief Get the last reported output shaft position
    /// @return Position in radians. The motor reports it wrapped over [-12.5, 12.5], this is unwrapped so it is
    /// continuous across that boundary, starting from the first reading
    inline float get_position_rad() const { return m_position_rad; }

    /// @brief Whether the motor has replied with status within STALE_TIMEOUT_MS and its last reply wasn't a rejection
    /// @return true if the motor's state can be trusted
    bool is_healthy() const;

  public:
    /// @brief Turn on the motor
    void write_motor_on();

    /// @brief Turn off the motor and clear its state
    void write_motor_off();

    /// @brief Stop the motor but don't clear its state
    void write_motor_stop();

  private:
    /// @brief The motor's gear ratio (determined by "motor_type" switch in the constructor)
    float m_gear_ratio = 0.0f;

    /// @brief The motor's output-side torque constant in Nm/A (determined by "motor_type" switch in the constructor)
    float m_torque_constant = 0.0f;

    /// @brief The motor's maximum torque in Nm (determined by "motor_type" switch in the constructor)
    float m_max_torque = 0.0f;

    /// @brief The motor's maximum speed in RPM (determined by "motor_type" switch in the constructor)
    float m_max_speed = 0.0f;

    /// @brief The rated current in A configured in the motor's driver (determined by "motor_type" switch in the
    /// constructor)
    float m_rated_current = 0.0f;

    /// @brief Fraction of rated current * Kt that torque commands are clamped to, a margin under the driver's cutoff
    static constexpr float TORQUE_LIMIT_MARGIN = 0.98f;

    /// @brief Last reported output shaft position in radians, unwrapped
    float m_position_rad = 0.0f;

    /// @brief Unwrapped position in raw counts, accumulated from the 16 bit position in each reply
    int32_t m_position_counts = 0;

    /// @brief Raw 16 bit position from the previous status reply, used to unwrap
    uint16_t m_last_position_raw = 0;

    /// @brief Whether a status reply has been received yet
    bool m_have_status = false;

    /// @brief When the last status reply was received, in millis()
    uint32_t m_last_status_ms = 0;

    /// @brief Whether the motor's last reply rejected the command (non-zero RES)
    bool m_rejected = false;

    /// @brief When a rejection was last logged, in millis(), to rate limit the log
    uint32_t m_last_reject_log_ms = 0;

    /// @brief Rejections since the last log
    uint32_t m_rejects_since_log = 0;

    /// @brief When the start command was last requested, in millis()
    uint32_t m_start_requested_ms = 0;

    /// @brief Whether a start command is in m_output waiting for write() to send it. Torque/speed commands don't
    /// overwrite it until it's sent
    mutable bool m_start_pending = false;

    /// @brief No status reply for this long and the motor is considered stale. Replies come back for every command,
    /// once per loop
    static constexpr uint32_t STALE_TIMEOUT_MS = 100;

    /// @brief While unhealthy, how often to resend the start command, in case the motor was powered after init
    static constexpr uint32_t RESTART_RETRY_MS = 250;

    /// @brief Minimum time between rejection log messages
    static constexpr uint32_t REJECT_LOG_INTERVAL_MS = 1000;

    /// @brief Decide whether a torque/speed command may be written to the output this loop
    /// @return false if a start command is waiting to be sent, or one was just queued because the motor is unhealthy
    bool prepare_command();

    /// @brief Put a command into the output frame addressed to this motor
    /// @param buf The 8 byte command to send
    void set_output(const uint8_t buf[8]);

    /// @brief Creates a command to reset the motor's configuration
    /// @param buf Output buffer to write command to
    void create_cmd_reset_configuration(uint8_t buf[8]);

    /// @brief Creates a command to refresh the motor's configuration
    /// @param buf Output buffer to write command to
    void create_cmd_refresh_configuration(uint8_t buf[8]);

    /// @brief Creates a command to modify the configuration
    /// @param buf Output buffer to write command to
    /// @param conf_type 1 byte. 0x00 indicates data is a 32-bit signed INTEGER. 0x01 indicates that data is a 32-bit
    /// signed FLOAT.
    /// @param conf_id 1 byte specifying which configuration to modify. these are found on page number 7 of
    /// https://14180476.s21i.faiusr.com/61/ABUIABA9GAAgqPvVqgYo-uLA7Ac.pdf?v=1708485774
    /// @param data 4 bytes of data to write to the configuration.
    void create_cmd_modify_configuration(uint8_t buf[8], uint8_t conf_type, uint8_t conf_id, uint32_t data);

    /// @brief Creates a command to retrieve the motor's configuration
    /// @param buf Output buffer to write command to
    /// @param conf_type 1 byte. 0x00 indicates data is a 32-bit signed INTEGER. 0x01 indicates that data is a 32-bit
    /// signed FLOAT.
    /// @param conf_id 1 byte specifying which configuration to retrieve.
    void create_cmd_retrieve_configuration(uint8_t buf[8], uint8_t conf_type, uint8_t conf_id);

    /// @brief Creates a command to start the motor
    /// @param buf Output buffer to write command to
    void create_cmd_start_motor(uint8_t buf[8]);

    /// @brief Creates a command to stop the motor
    /// @param buf Output buffer to write command to
    void create_cmd_stop_motor(uint8_t buf[8]);

    /// @brief Create a torque control command
    /// @param buf Output buffer to write command to
    /// @param torque Torque in unit of Nm
    void create_cmd_torque_control(uint8_t buf[8], float torque);

    /// @brief Create a speed control command
    /// @param buf Output buffer to write command to
    /// @param speed Speed in unit of RPM.
    void create_cmd_speed_control(uint8_t buf[8], float speed);

    /// @brief Create a stop control command
    /// @param buf Output buffer to write command to
    void create_cmd_stop_control(uint8_t buf[8]);

    /// @brief Create a modify parameter command
    /// @param buf Output buffer to write command to
    /// @param param_id 1 byte parameter id to modify (i.e. 0x00, 0x01, ...)
    /// @param data 4 bytes of data to write to the parameter
    void create_cmd_modify_parameter(uint8_t buf[8], uint8_t param_id, uint32_t data);

    /// @brief Create a retrieve parameter command
    /// @param buf Output buffer to write command to
    /// @param param_id 1 byte parameter id to retrieve (i.e. 0x00, 0x01, ...)
    void create_cmd_retrieve_parameter(uint8_t buf[8], uint8_t param_id);

    /// @brief Create a get version command
    /// @param buf Output buffer to write command to
    void create_cmd_get_version(uint8_t buf[8]);

    /// @brief Create a get fault command
    /// @param buf Output buffer to write command to
    void create_cmd_get_fault(uint8_t buf[8]);

    /// @brief Create an acknowledge fault command
    /// @param buf Output buffer to write command to
    void create_cmd_acknowledge_fault(uint8_t buf[8]);

    /// @brief Create a retrieve indicator command
    /// @param buf Output buffer to write command to
    /// @param indicator_id 1 byte indicator id to retrieve (i.e. 0x00, 0x01, ...)
    void create_cmd_retrieve_indicator(uint8_t buf[8], uint8_t indicator_id);

    /// @brief Create a calibration command
    /// @param buf Output buffer to write command to
    /// @param calibration_type 1 byte calibration type, 0x00 phase order calibration, 0x01 encoder calibration
    void create_cmd_calibration(uint8_t buf[8], uint8_t calibration_type);

    /// @brief Create an update firmware command
    /// @param buf Output buffer to write command to
    /// @param indicator_id the documentation doesn't say what this is for. niche command anyways.
    void create_cmd_update_firmware(uint8_t buf[8], uint8_t indicator_id);

    // Command byte definitions:

    // configuration commands

    /// @brief Reset configuration command byte
    static constexpr uint8_t CMD_RESET_CONFIGURATION = 0x81;
    /// @brief Refresh configuration command byte
    static constexpr uint8_t CMD_REFRESH_CONFIGURATION = 0x82;
    /// @brief Modify configuration command byte
    static constexpr uint8_t CMD_MODIFY_CONFIGURATION = 0x83;
    /// @brief Retrieve configuration command byte
    static constexpr uint8_t CMD_RETRIEVE_CONFIGURATION = 0x84;

    /// @brief Start motor command byte
    static constexpr uint8_t CMD_START_MOTOR = 0x91;
    /// @brief Stop motor command byte
    static constexpr uint8_t CMD_STOP_MOTOR = 0x92;
    /// @brief Torque control command byte
    static constexpr uint8_t CMD_TORQUE_CONTROL = 0x93;
    /// @brief Speed control command byte
    static constexpr uint8_t CMD_SPEED_CONTROL = 0x94;
    // note: position control (0x95) isn't used. On a GIM4310 it only moves when given a long execution time, and
    // resending it every loop with a short one doesn't move it at all, so position is controlled through torque.
    // A PTS (position,torque,speed) control command 0x96 is also mentioned in the docs, but it is marked
    // unsupported and has no usage details.

    /// @brief Stop control command byte
    static constexpr uint8_t CMD_STOP_CONTROL = 0x97;

    /// @brief Modify parameter command byte
    static constexpr uint8_t CMD_MODIFY_PARAMETER = 0xA1;
    /// @brief Retrieve parameter command byte
    static constexpr uint8_t CMD_RETRIEVE_PARAMETER = 0xA2;

    /// @brief Get version command byte
    static constexpr uint8_t CMD_GET_VERSION = 0xB1;
    /// @brief Get fault command byte
    static constexpr uint8_t CMD_GET_FAULT = 0xB2;
    /// @brief Aknowledge fault command byte
    static constexpr uint8_t CMD_ACKNOWLEDGE_FAULT = 0xB3;
    /// @brief Retrieve indicator command byte
    static constexpr uint8_t CMD_RETRIEVE_INDICATOR = 0xB4;

    /// @brief Calibration command byte
    static constexpr uint8_t CMD_CALIBRATION = 0xB5;

    /// @brief update firmware command byte
    static constexpr uint8_t CMD_UPDATE_FIRMWARE = 0xC1;
};
