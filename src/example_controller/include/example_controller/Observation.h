#pragma once

#include <array>
#include <Eigen/Dense>

namespace legged::example {

// Sensor observations after preprocessing: this is the ONLY input the controller sees.
// Platform layer (MuJoCo / real robot) is responsible for filling this struct.
struct Observation {
  double time = 0.0;
  Eigen::VectorXd jointPosition;   // 12, order LF_HAA..RH_KFE
  Eigen::VectorXd jointVelocity;   // 12
  Eigen::Quaterniond baseOrientation = Eigen::Quaterniond::Identity();  // w,x,y,z
  Eigen::Vector3d gyroBody = Eigen::Vector3d::Zero();                   // rad/s, body frame
  Eigen::Vector3d accelBody = Eigen::Vector3d::Zero();                  // specific force, body frame
  std::array<bool, 4> contacts{};  // LF, LH, RF, RH
};

}  // namespace legged::example
