#include "estimator_manager.hpp"
#include "estimator.hpp"
#include "linear_linkage.hpp"
#include "pitch_linkage.hpp"
#include "robot_state_array.hpp"

EstimatorManager::EstimatorManager() {}

EstimatorManager::~EstimatorManager() { estimators.clear(); }

void EstimatorManager::init(const std::vector<Cfg::Estimator> &estimator_configurations, SensorManager &sensor_manager,
                            CANManager &can, const RefData &ref_data) {
    available_states.clear();
    for (uint32_t i = 0; i < (uint32_t)(Cfg::StateName::StateNameCount); i++) {
        available_states.push_back(static_cast<Cfg::StateName>(i));
    }
    for (const Cfg::Estimator &estimator_config : estimator_configurations) {
        Serial.printf("Initializing estimator %u\n", static_cast<uint32_t>(estimator_config.estimator_type));
        init_estimator(estimator_config, sensor_manager, can, ref_data);
    }

    Serial.println("Estimator Manager initialized!");
}

void EstimatorManager::init_estimator(const Cfg::Estimator &estimator_config, SensorManager &sensor_manager,
                                      CANManager &can, const RefData &ref_data) {
    switch (estimator_config.estimator_type) {
    case Cfg::EstimatorType::GimbalAndChassis:
        estimators.push_back(
            std::make_unique<GimbalAndChassisEstimator>(estimator_config, sensor_manager, can, available_states));
        break;
    case Cfg::EstimatorType::FlywheelVelocity:
        estimators.push_back(
            std::make_unique<FlywheelEstimator>(estimator_config, sensor_manager, can, available_states, ref_data));
        break;
    case Cfg::EstimatorType::FeederPosition:
        estimators.push_back(
            std::make_unique<FeederEstimator>(estimator_config, sensor_manager, can, available_states));
        break;
    case Cfg::EstimatorType::LowerFeederPosition:
        estimators.push_back(
            std::make_unique<LowerFeederEstimator>(estimator_config, sensor_manager, can, available_states));
        break;
    case Cfg::EstimatorType::ArmJointPosition:
        estimators.push_back(
            std::make_unique<ArmJointEstimator>(estimator_config, sensor_manager, can, available_states, nullptr));
        break;
    case Cfg::EstimatorType::ArmLinkagePitchPosition:
        estimators.push_back(std::make_unique<ArmJointEstimator>(estimator_config, sensor_manager, can,
                                                                 available_states, &pitch_linkage::LINKAGE));
        break;
    case Cfg::EstimatorType::ArmLinkageLinearPosition:
        estimators.push_back(std::make_unique<ArmJointEstimator>(estimator_config, sensor_manager, can,
                                                                 available_states, &linear_linkage::LINKAGE));
        break;
    default:
        safety::safety_procedure("Invalid estimator type received in config: %u", safety::errorSeverity::Error,
                                 static_cast<uint32_t>(estimator_config.estimator_type));
        break;
    }
}

void EstimatorManager::step(RobotStateArray &current_state_array, int override) {
    RobotStateArray previous_state_array = current_state_array;

    for (auto &estimator : estimators) {
        estimator->step_states(current_state_array, previous_state_array, override);
        estimator->validate(current_state_array);
    }
}
