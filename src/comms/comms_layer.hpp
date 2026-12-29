#pragma once

#include "comms/config_data/robot_config.hpp" // for RobotConfig
#include "comms/data/comms_data.hpp"          // for CommsData
#include "comms/data/firmware_data.hpp"       // for FirmwareData
#include "comms/data/hive_data.hpp"           // for HiveData
#include "comms/data/packet_payload.hpp"      // for PacketPayload
#include "comms/ethernet_comms.hpp"           // for EthernetComms
#include "comms/hid_comms.hpp"                // for HIDComms
#include "config_data/robot_config.hpp"
#include "utils/sd/sd_manager.hpp"

constexpr const char *config_file_name = "config.dat";

#include <array>
#include <optional>

namespace Comms {

/// @brief The CommsLayer class is the top-level class for the communication layer. Handles HID and Ethernet
/// communications
class CommsLayer {
  public:
    /// @brief Defualt constructor
    CommsLayer();

    /// @brief Destructor
    ~CommsLayer();

  public:
    /// @brief Initializes the CommsLayer HID and Ethernet modules
    /// @return Exit status, 0 for success, < 0 for error
    int init_hid_ethernet();

    /// @brief Starts the CommsLayer, runs the Ethernet and HID communication modules
    /// @return Exit status, 0 for success, < 0 for error
    /// @note Should never return
    int run();
    /// @brief Requests the configuration data from the Hive and waits until it is fully received before returning, also saves config to sd card
    void configure();

  public:
    /// @brief Send a CommsData packet to the appropriate packet payload
    /// @param data The CommsData packet to send
    void queue_data(const CommsData *data);

    /// @brief Prepare and send packets to the appropriate physical layer
    /// @note This function should only be ran internally
    void send_packets();

    /// @brief Receive and process packets from the appropriate physical layer
    /// @note This function should only be ran internally
    void receive_packets();

    /// @brief Check if Ethernet is connected
    /// @return True if connected, false if not
    bool is_ethernet_connected();

    /// @brief Check if HID is connected
    /// @return True if connected, false if not
    bool is_hid_connected();

    /// @brief Clear all physical layer outgoing buffers
    void clear_outgoing_buffers();

    /// @brief Check if the configuration process is complete
    /// @return True if configuration is complete, false if not
    bool is_configured() const { return m_hive_data.config.is_configured(); }

    /// @brief Print live telemetry, packet sizes, and health statistics to Serial CLI
    void print_live_data();

  public:
    /// @brief Get the outgoing ethernet packet
    /// @return The outgoing ethernet packet
    EthernetPacket get_ethernet_outgoing();
    /// @brief Get the outgoing HID packet
    /// @return The outgoing HID packet
    HIDPacket get_hid_outgoing();
    /// @brief Set the incoming ethernet packet
    /// @param packet The incoming ethernet packet
    void set_ethernet_incoming(EthernetPacket &&packet);
    /// @brief Set the incoming HID packet
    /// @param packet The incoming HID packet
    void set_hid_incoming(HIDPacket &&packet);

    /// @brief Get the data from Firmware
    /// @note Populated on outgoing packets
    /// @return The firmware data
    FirmwareData &get_firmware_data();
    /// @brief Set the firmware data
    /// @param data The firmware data to set
    void set_firmware_data(FirmwareData &data);

    /// @brief Get the data from Hive
    /// @note Populated on incoming packets
    /// @return The hive data
    HiveData &get_hive_data();
    /// @brief Set the hive data
    /// @param data The hive data to set
    void set_hive_data(HiveData &data);

  private:
    /// @brief Initializes HID and starts its thread
    /// @return True if successful, false if failed
    bool initialize_hid();

    /// @brief Initializes Ethernet and starts its thread
    /// @return True if successful, false if failed
    bool initialize_ethernet();

    /// @brief Open the file object for the config_file on SdManager, creating one if needed
    /// @return The config file if opened successfully, or std::nullopt otherwise
    std::optional<SdFile> get_config_sd_file();

    /// @brief Read the config file on the SD card
    /// @return True if successful, false if not
    bool read_config_sd();

  private:
    /// @brief Ethernet physical layer
    Comms::EthernetComms m_ethernet;
    /// @brief Incoming ethernet packet
    EthernetPacket m_ethernet_incoming;
    /// @brief Outgoing ethernet packet
    EthernetPacket m_ethernet_outgoing;

    /// @brief HID physical layer
    Comms::HIDComms m_hid;
    /// @brief Incoming HID packet
    HIDPacket m_hid_incoming;
    /// @brief Outgoing HID packet
    HIDPacket m_hid_outgoing;

    /// @brief Caller-owned high-priority staging storage for Ethernet.
    std::array<uint8_t, ETHERNET_PACKET_PAYLOAD_SIZE> m_ethernet_high_priority_buffer{};
    /// @brief Caller-owned medium-priority staging storage for Ethernet.
    std::array<uint8_t, ETHERNET_PACKET_PAYLOAD_SIZE> m_ethernet_medium_priority_buffer{};
    /// @brief Packet payload for Ethernet.
    PacketPayload m_ethernet_payload{m_ethernet_high_priority_buffer.data(), m_ethernet_medium_priority_buffer.data(),
                                     ETHERNET_PACKET_PAYLOAD_SIZE};

    /// @brief Caller-owned high-priority staging storage for HID.
    std::array<uint8_t, HID_PACKET_PAYLOAD_SIZE> m_hid_high_priority_buffer{};
    /// @brief Caller-owned medium-priority staging storage for HID.
    std::array<uint8_t, HID_PACKET_PAYLOAD_SIZE> m_hid_medium_priority_buffer{};
    /// @brief Packet payload for HID.
    PacketPayload m_hid_payload{m_hid_high_priority_buffer.data(), m_hid_medium_priority_buffer.data(),
                                HID_PACKET_PAYLOAD_SIZE};

    /// @brief Hive data
    HiveData m_hive_data;

    /// @brief Firmware data
    FirmwareData m_firmware_data;

    /// @brief Timer for use in the configuration process
    Timer config_loop_timer;

    /// @brief Last Ethernet payload size packed and transmitted
    uint16_t m_last_ethernet_send_payload_size = 0;
};
extern CommsLayer comms_layer;
} // namespace Comms

// extern Comms::CommsLayer comms_layer;
