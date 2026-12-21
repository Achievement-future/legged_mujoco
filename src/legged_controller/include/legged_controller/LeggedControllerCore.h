#pragma once

#include <atomic>
#include <memory>
#include <string>

#include <Eigen/Dense>
#include <ocs2_mpc/SystemObservation.h>

#include <legged_api/ControlCommand.h>
#include <legged_api/Observation.h>

namespace legged {

// Configuration for the full modular locomotion stack:
//   OCS2 NMPC planner + state estimator + WBC (qpOASES) + safety + gait/target-command.
struct LeggedControllerConfig {
  std::string taskFile;
  std::string referenceFile;
  std::string urdfFile;
  std::string gaitFile;
  std::string cppadDir;   // OCS2 CppAD generated-code cache directory
  std::string sqpLogDir;  // OCS2 SQP iteration log directory
  bool useGroundTruth = false;
  bool useHierarchicalWbc = false;
  std::string initialGait;  // empty or "stance" => stay STANCE
};

// Reusable, platform-agnostic full-stack controller core.
//
// Owns and orchestrates:
//   - src/legged_interface (OCS2 OCP: dynamics/cost/constraints/self-collision via coal)
//   - src/legged_estimation (Eigen + Pinocchio KF / ground-truth estimator)
//   - src/legged_wbc (qpOASES QP WBC)
//   - src/legged_controller helpers (SafetyChecker/TargetTrajectoriesCommand/GaitReceiver)
//   - OCS2 SqpMpc + MPC_MRT_Interface (HPIPM/BLASFEO QP backend) background thread
//
// Public interface is only Observation -> ControlCommand (see src/legged_api).
// It has NO MuJoCo / GLFW / ROS dependency, so the same core can be driven by MujocoSim
// or a real hardware adapter app.
class LeggedControllerCore {
 public:
  explicit LeggedControllerCore(LeggedControllerConfig config);
  ~LeggedControllerCore();

  LeggedControllerCore(const LeggedControllerCore&) = delete;
  LeggedControllerCore& operator=(const LeggedControllerCore&) = delete;

  // Initialize estimation/MPC from the first observation, wait for the initial policy,
  // request initial gait (if configured) and start the MPC background thread.
  void reset(const Observation& initialObservation, double dt);

  // Advance the controller one control step (e.g. 500 Hz):
  // state estimation -> optional target command refresh -> MRT policy evaluation ->
  // WBC (qpOASES) -> safety check -> hybrid ControlCommand.
  ControlCommand update(const Observation& observation, double dt);

  // Thread-safe request to switch gait (inserted at the end of the MPC horizon).
  void requestGait(const std::string& gaitName);

  // Optional high-level velocity command in base frame [vx, vy, vz, wz].
  void setCmdVel(const Eigen::Vector4d& cmdVel);

  bool isRunning() const;
  // Latest OCS2 observation (for logging/visualization diagnostics; call from control thread).
  const ocs2::SystemObservation& observation() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace legged
