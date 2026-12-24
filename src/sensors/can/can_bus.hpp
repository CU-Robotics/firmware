#pragma once

#include <FlexCAN_T4.h>
#include <array>
#include <cstdint>

/// @brief The number of CAN busses that can be used
constexpr uint32_t CAN_NUM_BUSSES = 3u;

/// @brief One CAN bus, as the CANManager uses it. FlexCanBus is the Teensy's; a simulation or a test gives its own, and
/// everything above this (the CANManager and the motor drivers) runs unchanged.
class CanBus {
  public:
    /// @brief Use derived destructor
    virtual ~CanBus() = default;

    /// @brief Start the bus. Called once, before anything is read or written
    virtual void begin() = 0;

    /// @brief Take the oldest frame received
    /// @param msg Set to the frame, with msg.bus as FlexCAN sets it: the bus's index + 1
    /// @return True if there was one
    virtual bool read(CAN_message_t &msg) = 0;

    /// @brief Send a frame
    /// @param msg The frame
    virtual void write(const CAN_message_t &msg) = 0;
};

/// @brief Every bus, in the order of the bus IDs in the config
using CanBusses = std::array<CanBus *, CAN_NUM_BUSSES>;
