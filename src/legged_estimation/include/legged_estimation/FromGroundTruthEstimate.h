#pragma once

#include "legged_estimation/StateEstimateBase.h"

namespace legged {

// ROS-free port of legged_control's FromTopicStateEstimate ("cheater" estimator):
// instead of subscribing to /ground_truth/state it is fed simulator ground truth.
class FromGroundTruthEstimate : public StateEstimateBase {
 public:
  FromGroundTruthEstimate(PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                          const PinocchioEndEffectorKinematics& eeKinematics);

  void updateImu(const Eigen::Quaternion<scalar_t>& /*quat*/, const vector3_t& /*angularVelLocal*/,
                 const vector3_t& /*linearAccelLocal*/, const matrix3_t& /*orientationCovariance*/,
                 const matrix3_t& /*angularVelCovariance*/, const matrix3_t& /*linearAccelCovariance*/) override {}

  void setGroundTruth(const Eigen::Quaternion<scalar_t>& quat, const vector3_t& position,
                      const vector3_t& angularVelocityWorld, const vector3_t& linearVelocityWorld);

  vector_t update(scalar_t time, scalar_t period) override;

 private:
  Eigen::Quaternion<scalar_t> gtQuat_ = Eigen::Quaternion<scalar_t>::Identity();
  vector3_t gtPos_ = vector3_t::Zero();
  vector3_t gtAngularVelWorld_ = vector3_t::Zero();
  vector3_t gtLinearVelWorld_ = vector3_t::Zero();
};

}  // namespace legged
