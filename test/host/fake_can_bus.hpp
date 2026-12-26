/// @file fake_can_bus.hpp
/// @brief CAN busses for host tests: they keep what is sent, and receive what the test puts on them.
#pragma once

#include <Arduino.h>
#include <array>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <vector>

#include "sensors/can/can_bus.hpp"

/// @brief A CAN bus with no motors on it.
class FakeCanBus : public CanBus {
  public:
    void begin() override { begun = true; }

    /// @brief Take the oldest frame put on the bus. Looking at an empty bus takes 1 ms, so that waiting for one ends.
    bool read(CAN_message_t &msg) override {
        if (to_read.empty()) {
            host_fake_micros += 1000;
            return false;
        }
        msg = to_read.front();
        to_read.pop_front();
        return true;
    }

    void write(const CAN_message_t &msg) override { sent.push_back(msg); }

    /// @brief Put a frame on the bus for firmware to read.
    /// @param id The frame's ID.
    /// @param bytes Its data; the rest is zero.
    void receive(uint32_t id, std::initializer_list<uint8_t> bytes) {
        CAN_message_t msg;
        msg.id = id;
        msg.bus = index + 1;
        std::copy(bytes.begin(), bytes.end(), msg.buf);
        to_read.push_back(msg);
    }

    /// @brief This bus's ID in the config.
    uint8_t index = 0;
    /// @brief Whether the bus was started.
    bool begun = false;
    /// @brief Frames firmware sent, oldest first.
    std::vector<CAN_message_t> sent;
    /// @brief Frames for firmware to read, oldest first.
    std::deque<CAN_message_t> to_read;
};

/// @brief All three busses.
class FakeCanBusses {
  public:
    FakeCanBusses() {
        for (size_t i = 0; i < busses.size(); i++) {
            busses[i].index = static_cast<uint8_t>(i);
        }
    }

    /// @brief The busses, for a CANManager.
    CanBusses all() { return {&busses[0], &busses[1], &busses[2]}; }

    /// @brief One bus, by its ID in the config.
    FakeCanBus &operator[](size_t bus) { return busses[bus]; }

    /// @brief Forget everything sent so far.
    void clear() {
        for (FakeCanBus &bus : busses) {
            bus.sent.clear();
        }
    }

  private:
    std::array<FakeCanBus, CAN_NUM_BUSSES> busses;
};
