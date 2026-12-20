//
// Created by qiayuan on 2022/7/24.
// Standalone (ROS-free) adaptation for the MuJoCo sandbox.
//

#pragma once

#include "legged_estimation/StateEstimateBase.h"

#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>

namespace legged {
using namespace ocs2;

class KalmanFilterEstimate : public StateEstimateBase {
 public:
  KalmanFilterEstimate(PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                       const PinocchioEndEffectorKinematics& eeKinematics);

  vector_t update(scalar_t time, scalar_t period) override;

  void loadSettings(const std::string& taskFile, bool verbose);

  // Optional: fuse an externally measured base position (e.g. MoCap / simulator ground truth).
  void updatePositionEstimate(const vector3_t& position);

 protected:
  vector_t feetHeights_;

  // Config
  scalar_t footRadius_ = 0.02;
  scalar_t imuProcessNoisePosition_ = 0.02;
  scalar_t imuProcessNoiseVelocity_ = 0.02;
  scalar_t footProcessNoisePosition_ = 0.002;
  scalar_t footSensorNoisePosition_ = 0.005;
  scalar_t footSensorNoiseVelocity_ = 0.1;
  scalar_t footHeightSensorNoise_ = 0.01;

 private:
  size_t numContacts_, dimContacts_, numState_, numObserve_;

  matrix_t a_, b_, c_, q_, p_, r_;
  vector_t xHat_, ps_, vs_;
};

}  // namespace legged
