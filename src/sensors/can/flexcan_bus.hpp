#pragma once

#include "sensors/can/can_bus.hpp"

/// @brief One of the Teensy's CAN controllers
/// @tparam DEVICE Which one
template <CAN_DEV_TABLE DEVICE> class FlexCanBus final : public CanBus {
  public:
    /// @copydoc CanBus::begin
    /// @note CAN3 is FD-capable, but the classic FlexCAN_T4 template runs it in CAN 2.0 mode, same as CAN1/2
    void begin() override {
        m_can.begin();
        m_can.setBaudRate(1000000u); // 1Mbit baud
        m_can.enableFIFO(true);
    }

    /// @copydoc CanBus::read
    /// @note readFIFO, not read: read() checks a random source and returns 0 half the time
    bool read(CAN_message_t &msg) override { return m_can.readFIFO(msg); }

    /// @copydoc CanBus::write
    void write(const CAN_message_t &msg) override { m_can.write(msg); }

  private:
    /// @brief The controller's driver
    FlexCAN_T4<DEVICE, RX_SIZE_256, TX_SIZE_16> m_can;
};

// Because of how volatile FlexCAN_T4 objects are, there must only ever exist one instance of this class
// I'm deleting any copy and assignment constructors that may act to create a new instance

/// @brief The Teensy's three CAN busses
/// @note The construction of FlexCAN_T4 objects in of themselves alters processsor state.
/// When these are constructed incorrectly, it will exibit the folowing behavior:
///     reads are fine,
///     the first write will not hang, the processor will lock up some small (seemingly random) amount of time after the
///     write call.
/// Sometimes this even allows lines of code after the first write call to be ran (like prints).
/// Examples of incorrect construction of FlexCAN_T4 objects include:
///     construction in function scope (including main),
///     construction via new (likely, although this is never tested. It is an active issue on FlexCAN_T4's github
///     though), and construction via copy/assignment.
/// This is why we heavily manage the construction of the FlexCanBusses
class FlexCanBusses {
  public:
    /// @brief Default constructor. FlexCAN moment for forcing the definition to be in the cpp
    FlexCanBusses();

    /// @brief Destructor. In the cpp for the same reason as the constructor: FlexCAN_T4 keeps its bus pointers per
    /// source file, so if another file emits its own copy of the driver, its interrupt handlers do nothing
    ~FlexCanBusses();

    /// @brief Deleted copy and assignment constructors. This class should only ever have one instance
    /// @param copy The FlexCanBusses object to copy
    FlexCanBusses(const FlexCanBusses &copy) = delete;
    /// @brief Deleted copy and assignment constructors. This class should only ever have one instance
    /// @param copy The FlexCanBusses object to copy
    /// @return FlexCanBusses& The reference to this object
    FlexCanBusses &operator=(const FlexCanBusses &copy) = delete;

    /// @brief Get the busses for a CANManager. They live as long as this object
    /// @return The busses, in the order of their IDs in the config
    CanBusses busses() { return {&m_can1, &m_can2, &m_can3}; }

  private:
    /// @brief CAN bus 1
    FlexCanBus<CAN1> m_can1;
    /// @brief CAN bus 2
    FlexCanBus<CAN2> m_can2;
    /// @brief CAN bus 3
    FlexCanBus<CAN3> m_can3;
};
