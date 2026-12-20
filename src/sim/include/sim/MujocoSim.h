#pragma once

#include <mujoco/mujoco.h>

#include <Eigen/Dense>
#include <array>
#include <string>
#include <vector>

namespace legged {

struct ImuData {
  Eigen::Quaterniond orientation;        // w, x, y, z (Eigen convention)
  Eigen::Vector3d angularVelocity;       // local/body frame
  Eigen::Vector3d linearAcceleration;    // local/body frame (specific force)
};

class MujocoSim {
 public:
  MujocoSim(const std::string& xmlFile, const std::vector<std::string>& jointNames, double baseHeight = 0.3208);
  ~MujocoSim();
  MujocoSim(const MujocoSim&) = delete;
  MujocoSim& operator=(const MujocoSim&) = delete;

  void reset(const Eigen::VectorXd& defaultJointAngles);

  Eigen::VectorXd jointPositions() const;
  Eigen::VectorXd jointVelocities() const;
  ImuData imu() const;
  // footNames e.g. {"LF_FOOT", "LH_FOOT", "RF_FOOT", "RH_FOOT"}
  std::vector<bool> contacts(const std::vector<std::string>& footNames) const;

  Eigen::Vector3d basePosition() const;
  Eigen::Quaterniond baseOrientation() const;
  Eigen::Vector3d baseLinearVelocity() const;

  void setJointTorques(const Eigen::VectorXd& tau);
  void step();
  double timestep() const;

  mjModel* modelPtr() { return model_; }
  mjData* dataPtr() { return data_; }
  const mjModel* modelPtr() const { return model_; }
  const mjData* dataPtr() const { return data_; }

 private:
  mjModel* model_ = nullptr;
  mjData* data_ = nullptr;
  double baseHeight_;
  std::vector<int> jointQposAdr_, jointDofAdr_, actuatorIds_;
  int quatSensorAdr_ = -1, gyroSensorAdr_ = -1, accSensorAdr_ = -1;
  std::vector<int> footGeomIds_;  // -1 per foot when not found
};

}  // namespace legged
