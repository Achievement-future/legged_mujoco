#include "legged_estimation/FromGroundTruthEstimate.h"

namespace legged {

FromGroundTruthEstimate::FromGroundTruthEstimate(PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                                                 const PinocchioEndEffectorKinematics& eeKinematics)
    : StateEstimateBase(std::move(pinocchioInterface), std::move(info), eeKinematics) {}

void FromGroundTruthEstimate::setGroundTruth(const Eigen::Quaternion<scalar_t>& quat, const vector3_t& position,
                                             const vector3_t& angularVelocityWorld, const vector3_t& linearVelocityWorld) {
  gtQuat_ = quat;
  gtPos_ = position;
  gtAngularVelWorld_ = angularVelocityWorld;
  gtLinearVelWorld_ = linearVelocityWorld;
}

vector_t FromGroundTruthEstimate::update(scalar_t /*time*/, scalar_t /*period*/) {
  updateAngular(quatToZyx(gtQuat_), gtAngularVelWorld_);
  updateLinear(gtPos_, gtLinearVelWorld_);
  return rbdState_;
}

}  // namespace legged
