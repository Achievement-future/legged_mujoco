#include "legged_controller/TargetTrajectoriesCommand.h"

#include <algorithm>
#include <cmath>

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>

namespace legged {

TargetTrajectoriesCommand::TargetTrajectoriesCommand(const std::string& taskFile, const std::string& referenceFile) {
  loadData::loadCppDataType(referenceFile, "comHeight", comHeight_);
  defaultJointState_ = vector_t::Zero(12);
  loadData::loadEigenMatrix(referenceFile, "defaultJointState", defaultJointState_);
  loadData::loadCppDataType(referenceFile, "targetRotationVelocity", targetRotationVelocity_);
  loadData::loadCppDataType(referenceFile, "targetDisplacementVelocity", targetDisplacementVelocity_);
  loadData::loadCppDataType(taskFile, "mpc.timeHorizon", timeToTarget_);
}

TargetTrajectories TargetTrajectoriesCommand::targetPoseToTargetTrajectories(const vector_t& targetPose,
                                                                              const SystemObservation& observation,
                                                                              scalar_t targetReachingTime) const {
  const scalar_array_t timeTrajectory{observation.time, targetReachingTime};

  vector_t currentPose = observation.state.segment<6>(6);
  currentPose(2) = comHeight_;
  currentPose(4) = 0;
  currentPose(5) = 0;

  vector_array_t stateTrajectory(2, vector_t::Zero(observation.state.size()));
  stateTrajectory[0] << vector_t::Zero(6), currentPose, defaultJointState_;
  stateTrajectory[1] << vector_t::Zero(6), targetPose, defaultJointState_;

  const vector_array_t inputTrajectory(2, vector_t::Zero(observation.input.size()));
  return {timeTrajectory, stateTrajectory, inputTrajectory};
}

TargetTrajectories TargetTrajectoriesCommand::goalToTargetTrajectories(const vector_t& goal,
                                                                       const SystemObservation& observation) const {
  const scalar_t rotationTime = std::abs(goal(3)) / targetRotationVelocity_;
  const scalar_t displacement = std::sqrt(goal(0) * goal(0) + goal(1) * goal(1));
  const scalar_t displacementTime = displacement / targetDisplacementVelocity_;
  const scalar_t estimateTimeToTarget = std::max(rotationTime, displacementTime);

  vector_t targetPose(6);
  targetPose(0) = goal(0);
  targetPose(1) = goal(1);
  targetPose(2) = comHeight_;
  targetPose(3) = goal(3);
  targetPose(4) = 0;
  targetPose(5) = 0;

  const scalar_t targetReachingTime = observation.time + estimateTimeToTarget;
  return targetPoseToTargetTrajectories(targetPose, observation, targetReachingTime);
}

TargetTrajectories TargetTrajectoriesCommand::cmdVelToTargetTrajectories(const vector_t& cmdVel,
                                                                         const SystemObservation& observation) const {
  const vector_t currentPose = observation.state.segment<6>(6);
  const Eigen::Matrix<scalar_t, 3, 1> zyx = currentPose.tail(3);
  vector_t cmdVelRot = getRotationMatrixFromZyxEulerAngles(zyx) * cmdVel.head(3);

  const scalar_t timeToTarget = timeToTarget_;
  vector_t targetPose(6);
  targetPose(0) = currentPose(0) + cmdVelRot(0) * timeToTarget;
  targetPose(1) = currentPose(1) + cmdVelRot(1) * timeToTarget;
  targetPose(2) = comHeight_;
  targetPose(3) = currentPose(3) + cmdVel(3) * timeToTarget;
  targetPose(4) = 0;
  targetPose(5) = 0;

  const scalar_t targetReachingTime = observation.time + timeToTarget;
  auto trajectories = targetPoseToTargetTrajectories(targetPose, observation, targetReachingTime);
  trajectories.stateTrajectory[0].head(3) = cmdVelRot;
  trajectories.stateTrajectory[1].head(3) = cmdVelRot;
  return trajectories;
}

}  // namespace legged
