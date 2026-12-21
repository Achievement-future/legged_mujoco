#pragma once

#include "example_controller/ControlCommand.h"
#include "example_controller/Observation.h"

namespace legged::example {

struct JointPdStandConfig {
  Eigen::VectorXd defaultJointPosition;  // 12
  double kp = 40.0;                      // N*m/rad
  double kd = 1.5;                       // N*m*s/rad
  double torqueLimit = 33.5;             // N*m per joint
};

// Concrete example controller: joint-space PD hold at the default stance pose.
// Pure algorithm module: no MuJoCo / OCS2 / ROS / GLFW dependencies.
class JointPdStandController {
 public:
  explicit JointPdStandController(JointPdStandConfig config);

  // Reset internal state using the current observation (called once at startup).
  void reset(const Observation& observation);

  // Input: preprocessed observation + control period dt. Output: joint torque command.
  ControlCommand update(const Observation& observation, double dt);

 private:
  JointPdStandConfig config_;
  Eigen::VectorXd targetJointPosition_;
};

}  // namespace legged::example
