#pragma once

#include <Eigen/Dense>

namespace legged::example {

// Controller output consumed by the platform layer.
// For the simple torque controller only jointTorque is used; hybrid fields are provided
// so the same interface can also express the legged_control hybrid command semantics
// tau = kp*(posDes - q) + kd*(velDes - dq) + ff.
struct ControlCommand {
  Eigen::VectorXd jointTorque;     // feed-forward torque tau (size 12)
  Eigen::VectorXd positionDesired;
  Eigen::VectorXd velocityDesired;
  double kp = 0.0;
  double kd = 0.0;
};

}  // namespace legged::example
