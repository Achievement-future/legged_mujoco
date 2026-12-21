#include "example_controller/JointPdStandController.h"

#include <algorithm>
#include <stdexcept>

namespace legged::example {

JointPdStandController::JointPdStandController(JointPdStandConfig config)
    : config_(std::move(config)), targetJointPosition_(config_.defaultJointPosition) {
  if (config_.defaultJointPosition.size() <= 0) {
    throw std::invalid_argument("JointPdStandController: empty defaultJointPosition");
  }
}

void JointPdStandController::reset(const Observation& observation) {
  if (observation.jointPosition.size() != config_.defaultJointPosition.size()) {
    throw std::invalid_argument("JointPdStandController: joint position size mismatch");
  }
  targetJointPosition_ = config_.defaultJointPosition;
}

ControlCommand JointPdStandController::update(const Observation& observation, double /*dt*/) {
  const int n = static_cast<int>(targetJointPosition_.size());
  if (observation.jointPosition.size() != n || observation.jointVelocity.size() != n) {
    throw std::invalid_argument("JointPdStandController: observation size mismatch");
  }

  ControlCommand cmd;
  cmd.jointTorque = Eigen::VectorXd::Zero(n);
  cmd.positionDesired = targetJointPosition_;
  cmd.velocityDesired = Eigen::VectorXd::Zero(n);
  cmd.kp = 0.0;
  cmd.kd = 0.0;

  for (int i = 0; i < n; ++i) {
    const double tau = config_.kp * (targetJointPosition_(i) - observation.jointPosition(i)) -
                       config_.kd * observation.jointVelocity(i);
    cmd.jointTorque(i) = std::clamp(tau, -config_.torqueLimit, config_.torqueLimit);
  }
  return cmd;
}

}  // namespace legged::example
