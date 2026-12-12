#pragma once

#include "hid_packet.hpp" // for HIDPacket

namespace Comms {

/// @brief The communications layer between Hive and Teensy
class HIDComms {
  public:
    /// @brief Default constructor
    HIDComms();

  public:
    /// @brief Initialize the HID
    void init();

    /// @brief Send an HID packet to Hive
    /// @param packet The packet to send
    /// @return True if successful, false if failed
    bool send_packet(HIDPacket &packet);

    /// @brief Receive an HID packet from Hive
    /// @param packet The packet to fill with data
    /// @return True if successful, false if failed
    bool recv_packet(HIDPacket &packet);

    /// @brief Get the connection status
    /// @return True if connected, false if not
    bool is_connected() const;

    /// @brief Get the current initialized status of the HID layer
    /// @return True if the HID layer is initialized
    bool is_initialized() const;

    /// @brief Print the outgoing packet
    /// @note This massively slows the loop down
    void print_outgoing();

    /// @brief Print the incomming packet
    /// @note This massively slows the loop down
    void print_incoming();

    /// @brief Get the total number of packets received over HID
    /// @return Total packets received
    uint64_t get_packets_read() const { return m_packetsRead; }

    /// @brief Get the total number of packets successfully sent over HID
    /// @return Total packets sent
    uint64_t get_packets_sent() const { return m_packetsSent; }

    /// @brief Get the total number of packets that failed to send over HID
    /// @return Total packets failed
    uint64_t get_packets_failed() const { return m_packetsFailed; }

  private:
    /// @brief An encapsulating struct around the packet received from Hive
    HIDPacket m_incomingPacket{};
    /// @brief An encapsulating struct around the packet to be sent to Hive
    HIDPacket m_outgoingPacket{};

    /// @brief Counter on how many packets have been received
    long long unsigned m_packetsRead = 0;
    /// @brief Counter on how many packets have been sent
    long long unsigned m_packetsSent = 0;
    /// @brief Counter on how many packets have failed to be sent
    /// @note This is only incremented on a failed write, not read
    long long unsigned m_packetsFailed = 0;

    /// @brief A flag to specifiy whether the last call to recv_packet was successful
    /// @note If HID does not actually have a connection, it's writes will block
    /// @note this flag is used to only write when it actually received a packet
    bool m_received_last = false;
};

extern HIDComms comms;

} // namespace Comms
