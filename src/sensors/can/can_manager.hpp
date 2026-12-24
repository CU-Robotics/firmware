#pragma once

#include "can_bus.hpp"
#include "motor.hpp"
#include <map>
#include <memory>
#include <vector>

/// @brief The maximum number of motors that can be connected to a single bus
constexpr uint32_t CAN_MAX_MOTORS_PER_BUS = 8u;

/// @brief The maximum number of motors that can be connected to the system. Derrived from the max motors per bus
/// assuming bus 3 only holds non-RM motors
constexpr uint32_t CAN_MAX_MOTORS = CAN_NUM_BUSSES * CAN_MAX_MOTORS_PER_BUS;

/// @brief CAN bus 1 ID
constexpr uint32_t CAN_1 = 0u;
/// @brief CAN bus 2 ID
constexpr uint32_t CAN_2 = 1u;
/// @brief CAN bus 3 ID
constexpr uint32_t CAN_3 = 2u;

/// @brief The overall manager for the CAN busses and motors
/// @note This touches no hardware beyond the busses it is given, so a simulation can run it as the robot does
class CANManager {
  public:
    /// @brief Construct a manager with no motors yet
    /// @param busses The busses, in the order of their IDs in the config. They must outlive this object
    explicit CANManager(const CanBusses &busses) : m_busses(busses) {}

    /// @brief Deleted copy and assignment constructors. This class should only ever have one instance
    /// @param copy The CANManager object to copy
    CANManager(const CANManager &copy) = delete;
    /// @brief Deleted copy and assignment constructors. This class should only ever have one instance
    /// @param copy The CANManager object to copy
    /// @return CANManager& The reference to this object
    CANManager &operator=(const CANManager &copy) = delete;

    /// @brief Destructor, the motor map cleans itself up
    ~CANManager() = default;

  public:
    /// @brief Initialize the CAN buses and motor map
    /// @param motor_configs The vector of motor configurations read from the config yaml
    void init(const std::vector<Cfg::Motor> &motor_configs);

    /// @brief Configure a motor and add it to the motor map
    /// @param motor_config The configuration for the motor to configure, read from the config yaml
    void configure_motor(const Cfg::Motor &motor_config);

    /// @brief Read data from all busses and distribute them to the correct motors
    void read();

    /// @brief Issue write commands to all motors on each bus
    /// @note This issues a CAN command over the bus
    void write();

    /// @brief Send the state of all motors to comms
    void send_to_comms() const;

    /// @brief Issue zero torque commands to all motors
    /// @note This immediately issues a CAN command over the bus
    void zero_all_motors();

    /// @brief Write a torque command to a specific motor by name
    /// @param motor_name The name of the motor to write to
    /// @param torque The torque command to write to the motor
    void write_motor_torque_by_name(Cfg::MotorName motor_name, float torque);

    /// @brief Print the state of all motors
    void print_state() const;

    /// @brief Print the state of a specific motor
    /// @param motor_name The name of the motor to print the state of
    void print_motor_state_by_name(Cfg::MotorName motor_name) const;

    /// @brief Get the underlying motor object by name
    /// @param motor_name The name of the motor to get
    /// @return The motor object if it exists, std::nullopt if it does not
    /// @note You can use the motor's get_type to determine the type of motor and dynamic_cast to the correct motor type
    std::shared_ptr<Motor> get_motor_by_name(Cfg::MotorName motor_name);

    /// @brief Get the state of a specific motor by name
    /// @param motor_name The name of the motor to get the state of
    /// @return The state of the motor if the motor exists, std::nullopt if it does not
    MotorState get_motor_state_by_name(Cfg::MotorName motor_name) const;

  private:
    /// @brief Verify that all motors are online and ready
    void init_motors();

    /// @brief Iterates through all the motors and tries to give the message to the correct one
    /// @param msg The message to distribute
    /// @return The motor that successfully read the message or Cfg::MotorName::UnsetMotorName if no motor read the
    /// message
    Cfg::MotorName distribute_msg(CAN_message_t &msg);

  private:
    /// @brief The busses, indexed by bus ID
    CanBusses m_busses;

    /// @brief Map of motor name to allocated motor object pointer
    std::map<Cfg::MotorName, std::shared_ptr<Motor>> m_motor_name_map;

    /// @brief The timeout for motor initialization in milliseconds. Most motors respond within 1-2 ms
    static constexpr uint32_t m_motor_init_timeout = 250u;
};
