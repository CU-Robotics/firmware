#pragma once

#include "Arduino.h" // for access to HardwareSerial defines
#include "comms/config_data/transmitter.hpp"
#include "comms/data/dr16_data.hpp"
#include "transmitter.hpp"
#include "utils/timing.hpp"
#include <cstdint> // for access to fixed-width types

constexpr uint16_t DR16_PACKET_SIZE = 18;      // the size in bytes of a DR16-Receiver packet
constexpr uint16_t DR16_INPUT_VALUE_COUNT = 7; // the size in floats of the normalized input

constexpr uint16_t DR16_CONTROLLER_INPUT_HIGH = 1684; // the maximum joystick input value
constexpr uint16_t DR16_CONTROLLER_INPUT_LOW = 364;   // the minimum joystick input value
constexpr uint16_t DR16_CONTROLLER_INPUT_ZERO = 1024; // the medium joystick input value

constexpr uint16_t DR16_CONTROLLER_SWITCH_HIGH = 3; // the maximum switch input value
constexpr uint16_t DR16_CONTROLLER_SWITCH_LOW = 1;  // the minimum switch input value

constexpr uint32_t DR16_FAIL_STATE_TIMEOUT =
    250000; // time in us since last data packet that signifies a controller timeout

constexpr uint32_t DR16_ALIGNMENT_TIMEOUT = 25000; // max time in us that the alignment can take
constexpr uint32_t DR16_ALIGNMENT_LONG_INTERVAL_THRESHOLD =
    1000; // time in us that signifies a packet break rather than just another incoming byte

/// DR16 Packet Structure
/// Translated from the DJI RoboMaster receiver user manual:
/// https://rm-static.djicdn.com/tem/17348/4.RoboMaster%20%E6%9C%BA%E5%99%A8%E4%BA%BA%E4%B8%93%E7%94%A8%E9%81%A5%E6%8E%A7%E5%99%A8%EF%BC%88%E6%8E%A5%E6%94%B6%E6%9C%BA%EF%BC%89%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8C.pdf

// Total size: 18 bytes. Each cell is 'channel.bit', e.g. c0.10 is bit 10 of channel c0.
//
// Byte | bit 7  bit 6  bit 5  bit 4  bit 3  bit 2  bit 1  bit 0
// -----+--------------------------------------------------------
// 1    | c0.7   c0.6   c0.5   c0.4   c0.3   c0.2   c0.1   c0.0
// 2    | c1.4   c1.3   c1.2   c1.1   c1.0   c0.10  c0.9   c0.8
// 3    | c2.1   c2.0   c1.10  c1.9   c1.8   c1.7   c1.6   c1.5
// 4    | c2.9   c2.8   c2.7   c2.6   c2.5   c2.4   c2.3   c2.2
// 5    | c3.6   c3.5   c3.4   c3.3   c3.2   c3.1   c3.0   c2.10
// 6    | s2.1   s2.0   s1.1   s1.0   c3.10  c3.9   c3.8   c3.7
// 7    | mX bits 0-7
// 8    | mX bits 8-15
// 9    | mY bits 0-7
// 10   | mY bits 8-15
// 11   | mZ bits 0-7
// 12   | mZ bits 8-15
// 13   | m1 bits 0-7
// 14   | m2 bits 0-7
// 15   | key bits 0-7
// 16   | key bits 8-15
// 17   | reserved (wheel bits 0-7)
// 18   | reserved (wheel bits 5-7)

// Channel | Physical action        | Value range [low - center - high]
// --------+------------------------+-----------------------------------
// c0      | Right joystick X-axis  | [364 - 1024 - 1684]
// c1      | Right joystick Y-axis  | [364 - 1024 - 1684]
// c2      | Left joystick X-axis   | [364 - 1024 - 1684]
// c3      | Left joystick Y-axis   | [364 - 1024 - 1684]
// s1      | Left switch            | [1 - 3]
// s2      | Right switch           | [1 - 3]
// mX      | Mouse X-axis           | [-32768 - 0 - 32767]
// mY      | Mouse Y-axis           | [-32768 - 0 - 32767]
// mZ      | Mouse Z-axis           | [-32768 - 0 - 32767]
// m1      | Mouse left button      | [0 - 1]
// m2      | Mouse right button     | [0 - 1]
// key     | Keyboard keys          | bitmap, 1 = pressed (see below)
// wheel   | Wheel axis             | [364 - 1024 - 1684]

// Key bitmap
// bit | 0  1  2  3  4  5  6      7
// key | W  S  A  D  Q  E  Shift  Ctrl

/// @brief Wrapper for reading and mapping input from the DR16-Receiver and associated controller
class DR16 : public Transmitter {
  public:
    /// @brief Constructor, left empty
    /// @param config_ reference to config struct for this sensor
    DR16(const Cfg::DR16 &config_);
    /// @brief Destructor, left empty
    ~DR16() {};

    /// @brief Initializes DR16 receiver, starts the Serial interface, and zeros input buffers
    void init() override;

    /// @brief Attempts to read a full packet from the receiver. This function shouldn't be ran more than 100kHz
    void read() override;
    /// @brief Whether the DR16 is in safety mode, determined if the left switch is in the forward position or if the
    /// DR16 is disconnected.
    /// @return true if in safety mode, false if not in safety mode
    bool is_safety_mode() override;
    /// @brief Whether the DR16 is in hive mode, determined if the left switch is in the backward position.
    /// @return true if in hive mode, false if not in hive mode
    bool is_hive_mode() override;
    /// @brief Whether the DR16 is in teensy mode, determined if the left switch is in the middle position.
    /// @return true if in teensy mode, false if not in teensy mode
    bool is_teensy_mode() override;

    /// @copydoc Transmitter::mode_changed
    bool mode_changed() override;

    /// @copydoc Transmitter::manual_controls
    void manual_controls(const RobotStateArray &estimated_state_array, RobotStateArray &target_state_array,
                         bool not_safety_mode, float &feed, float &last_feed) override;

  public:
    /// @brief Zeros the normalized input array
    void zero();
    /// @brief Returns the fail bit. Set only if invalid packets have been received for more then 250ms
    /// @return Failure status
    uint8_t is_fail() { return m_fail; }

    /// @brief Returns a the current connection status for the dr16 controller
    /// @return true for connected false for not connected
    bool is_connected() { return m_connected; }

    /// @brief Get the 7 float length input buffer. These values are normalized [-1, 1]
    /// @return float buffer
    float *get_input();

    /// @brief Get right stick x value
    /// @return Right stick x value [-1.f, 1.f]
    float get_r_stick_x();

    /// @brief Get right stick y value
    /// @return Right stick y value [-1.f, 1.f]
    float get_r_stick_y();

    /// @brief Get left stick x value
    /// @return Left stick x value [-1.f, 1.f]
    float get_l_stick_x();

    /// @brief Get left stick y value
    /// @return Left stick y value [-1.f, 1.f]
    float get_l_stick_y();

    /// @brief Get wheel value
    /// @return Wheel value [-1.f, 1.f]
    float get_wheel();

    /// @brief Get left switch value
    /// @return Switch value [1, 2, 3]
    SwitchPos get_l_switch();

    /// @brief Get right switch value
    /// @return Switch value [1, 2, 3]
    SwitchPos get_r_switch();

    /// @brief Prints the normalized input buffer
    void print() override;

    /// @brief Prints the raw 18-byte packet from the receiver
    void print_raw() override;
    /// @brief Prints a formatted dashboard of live DR16 values
    void print_live_data() override;

    /// @brief Get mouse velocity x
    /// @return Amount of points since last read
    int get_mouse_x();

    /// @brief Get mouse velocity y
    /// @return Amount of points since last read
    int get_mouse_y();

    /// @brief Get mouse velocity z (scroll wheel)
    /// @return Amount of points since last read
    int get_mouse_z();

    /// @brief status of left mouse button
    /// @return Is left mouse button pressed
    bool get_l_mouse_button();

    /// @brief status of right mouse button
    /// @return Is right mouse button pressed
    bool get_r_mouse_button();

    /// @brief Get raw 18-byte packet
    /// @return 18-byte packet
    uint8_t *get_raw() { return m_inputRaw; }

    /// @brief Get the state of all the keys
    /// @return Keys struct containing the state of all the keys
    Keys get_keys() { return keys; }

    /// @brief Send the current DR16 data to comms
    void send_to_comms() override;

    /// @brief A simple check to see if read data is within expected values
    /// @return True/false whether data is deemed valid or not
    bool is_data_valid();

  private:
    /// @brief getter for transmitter data
    /// @return Filled Transmitter data struct
    DR16Data get_dr16_data();

    /// @brief Maps the input value to a specified value range
    /// @param value the input value
    /// @param in_low the lowest value the input could be
    /// @param in_high the highest value the input could be
    /// @param out_low the lowest the mapped value should be
    /// @param out_high the highest the mapped value should be
    /// @return Mapped input in the range of [out_low, out_high]
    float bounded_map(int value, int in_low, int in_high, int out_low, int out_high);

    /// @brief Configuration struct for the DR16 transmitter.
    const Cfg::DR16 &config;

    /// @brief previous left switch position, used for detecting toggles
    SwitchPos prev_l_switch_pos = SwitchPos::FORWARD; // used for tracking switch toggles
    /// @brief Whether the mode has been changed in between the last two reads.
    bool mode_changed_flag = false;

    /// @brief Keep track of mouse x velocity
    int16_t mouse_x = 0;
    /// @brief Keep track of mouse y velocity
    int16_t mouse_y = 0;
    /// @brief Keep track of mouse z velocity (scroll wheel)
    int16_t mouse_z = 0;
    /// @brief Keep track of left mouse button status
    bool l_mouse_button = 0;
    /// @brief Keep track of right mouse button status
    bool r_mouse_button = 0;
    /// @brief Keep track of key presses
    Keys keys;

    // manual controls
    /// @brief Mouse x axis position
    float transmitter_pos_x = 0;
    /// @brief Mouse y axis position
    float transmitter_pos_y = 0;
    /// @brief Mouse x axis position from ref
    float vtm_pos_x = 0;
    /// @brief Mouse y axis position from ref
    float vtm_pos_y = 0;
    /// @brief Position offset for chassis x (so the sentry doesn't drive to 0,0)
    float pos_offset_x = 0;
    /// @brief Position offset for chassis y (so the sentry doesn't drive to 0,0)
    float pos_offset_y = 0;

    /// @brief Timer for control input for integrating mouse velocities into position target for manual controls
    Timer control_input_timer;
    /// @brief Timer for tracking long loops that can happen at startup or halts
    Timer timer;

  public:
    /// @brief normalized input buffer
    float m_input[DR16_INPUT_VALUE_COUNT] = {0};

    /// @brief raw input split into the 7 input channels
    float m_inputRawSeperated[DR16_INPUT_VALUE_COUNT] = {0};

    /// @brief non-normalized, raw 18 byte packet
    uint8_t m_inputRaw[DR16_PACKET_SIZE] = {0};

    /// @brief stores previous time value (in micros) for use in calculating a dt
    uint32_t m_prevTime = 0;
    /// @brief time since last valid packet
    uint32_t m_failTime = 0;
    /// @brief fail state
    uint8_t m_fail = false;
    /// @brief connection status
    uint8_t m_connected = false;
    /// @brief keeps track of what time the last packet came in
    uint32_t m_disctTime = 0;
};
