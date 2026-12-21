#pragma once

#include <Eigen/Dense>

namespace legged::example {

// Platform-agnostic controller output contract.
// Hybrid command semantics (same as legged_control / LeggedHWSim):
//   tau = kp * (positionDesired - q) + kd * (velocityDesired - dq) + jointTorque
// A pure torque controller simply sets kp = kd = 0 and fills jointTorque.
struct ControlCommand {
  Eigen::VectorXd jointTorque;      // feed-forward torque tau (size 12)
  Eigen::VectorXd positionDesired;  // optional, size 12
  Eigen::VectorXd velocityDesired;  // optional, size 12
  double kp = 0.0;
  double kd = 0.0;
};

}  // namespace legged::example
