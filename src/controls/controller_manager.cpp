#include "controller_manager.hpp"
#include "linear_linkage.hpp"
#include "pitch_linkage.hpp"
#include "utils/system_log.hpp"

void ControllerManager::init(const std::vector<Cfg::Controller> &controller_configurations, CANManager &can,
                             const std::vector<Cfg::State> &state_config, const RefData &ref_data) {
    available_motors.clear();
    for (size_t i = 0; i < static_cast<size_t>(Cfg::MotorName::MotorNameCount); i++) {
        available_motors.push_back(static_cast<Cfg::MotorName>(i));
    }
    for (const Cfg::Controller &controller_config : controller_configurations) {
        init_controller(controller_config, can, state_config, ref_data);
    }

    Serial.println("Controller Manager initialized!");
}

void ControllerManager::init_controller(const Cfg::Controller &controller_config, CANManager &can,
                                        const std::vector<Cfg::State> &state_config, const RefData &ref_data) {
    switch (controller_config.controller_type) {
    case Cfg::ControllerType::UnsetControllerType:
        SystemLog.error(Subsystem::Controls, "ControllerManager::init_controller: Unset controller type, skipping");
        break;
    case Cfg::ControllerType::XDriveController:
        controllers.push_back(std::make_unique<XDriveController>(controller_config, can, available_motors, ref_data));
        break;
    case Cfg::ControllerType::YawController:
        controllers.push_back(std::make_unique<YawController>(controller_config, can, available_motors));
        break;
    case Cfg::ControllerType::PitchController:
        controllers.push_back(std::make_unique<PitchController>(controller_config, can, available_motors));
        break;
    case Cfg::ControllerType::FlywheelController:
        controllers.push_back(std::make_unique<FlywheelController>(controller_config, can, available_motors));
        break;
    case Cfg::ControllerType::FeederController:
        controllers.push_back(std::make_unique<FeederController>(controller_config, can, available_motors));
        break;
    case Cfg::ControllerType::LowerFeederController:
        controllers.push_back(
            std::make_unique<LowerFeederController>(controller_config, can, available_motors, state_config));
        break;
    case Cfg::ControllerType::ArmJointController:
        controllers.push_back(std::make_unique<ArmJointController>(controller_config, can, available_motors, nullptr));
        break;
    case Cfg::ControllerType::ArmLinkagePitchController:
        controllers.push_back(
            std::make_unique<ArmJointController>(controller_config, can, available_motors, &pitch_linkage::LINKAGE));
        break;
    case Cfg::ControllerType::ArmLinkageLinearController:
        controllers.push_back(
            std::make_unique<ArmJointController>(controller_config, can, available_motors, &linear_linkage::LINKAGE));
        break;
    case Cfg::ControllerType::ClawController:
        controllers.push_back(std::make_unique<ClawController>(controller_config, can, available_motors));
        break;
    default:
        SystemLog.error(Subsystem::Controls, "ControllerManager::init_controller: Unrecognized controller type %d\n",
                        controller_config.controller_type);
        break;
    }
}

void ControllerManager::step(RobotStateArray &reference_array, RobotStateArray &estimate_array,
                             RobotStateArray &target_array, bool safety_mode_active) {
    for (const auto &controller : controllers) {
        controller->set_safety_mode(safety_mode_active);
        controller->validate(reference_array, estimate_array);
        controller->step(reference_array, estimate_array, target_array);
    }
}
