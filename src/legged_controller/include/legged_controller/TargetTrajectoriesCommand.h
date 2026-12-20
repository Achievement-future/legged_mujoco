#pragma once

#include <string>

#include <ocs2_core/Types.h>
#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_mpc/SystemObservation.h>

namespace legged {
using namespace ocs2;

// ROS-free port of legged_control's TargetTrajectoriesPublisher math:
// converts high-level velocity / goal commands into OCS2 TargetTrajectories.
class TargetTrajectoriesCommand {
 public:
  TargetTrajectoriesCommand(const std::string& taskFile, const std::string& referenceFile);

  TargetTrajectories targetPoseToTargetTrajectories(const vector_t& targetPose, const SystemObservation& observation,
                                                    scalar_t targetReachingTime) const;

  TargetTrajectories goalToTargetTrajectories(const vector_t& goal, const SystemObservation& observation) const;

  // cmdVel: [vx, vy, vz, wz] in base frame
  TargetTrajectories cmdVelToTargetTrajectories(const vector_t& cmdVel, const SystemObservation& observation) const;

 private:
  scalar_t targetDisplacementVelocity_ = 0.5;
  scalar_t targetRotationVelocity_ = 1.57;
  scalar_t comHeight_ = 0.3;
  scalar_t timeToTarget_ = 1.0;
  vector_t defaultJointState_;
};

}  // namespace legged
