#pragma once

#include <array>
#include <Eigen/Dense>

namespace legged {

// Platform-agnostic sensor observation contract shared by controllers, estimator adapters,
// and applications. Platform layer (MuJoCo / real robot) fills this struct.
struct Observation {
  double time = 0.0;
  Eigen::VectorXd jointPosition;   // 12, order LF_HAA/HFE/KFE, LH_..., RF_..., RH_...
  Eigen::VectorXd jointVelocity;   // 12
  Eigen::Quaterniond baseOrientation = Eigen::Quaterniond::Identity();  // w,x,y,z
  Eigen::Vector3d gyroBody = Eigen::Vector3d::Zero();                   // rad/s, body frame
  Eigen::Vector3d accelBody = Eigen::Vector3d::Zero();                  // specific force, body frame
  std::array<bool, 4> contacts{};  // LF, LH, RF, RH

  // Optional base ground truth (e.g. simulator "cheater" estimator or MoCap).
  // Controllers/estimators that do not need it leave hasBaseGroundTruth = false.
  bool hasBaseGroundTruth = false;
  Eigen::Vector3d basePosition = Eigen::Vector3d::Zero();        // world frame
  Eigen::Vector3d baseLinearVelocity = Eigen::Vector3d::Zero();  // world frame
};

}  // namespace legged
