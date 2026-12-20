#pragma once

#include <memory>
#include <mutex>
#include <string>

#include <ocs2_legged_robot/gait/GaitSchedule.h>
#include <ocs2_legged_robot/gait/ModeSequenceTemplate.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>

namespace legged {
using namespace ocs2;
using namespace ocs2::legged_robot;

// ROS-free replacement for ocs2_legged_robot_ros's GaitReceiver: holds a pending
// gait request and inserts it into the GaitSchedule at the end of the MPC horizon
// right before the solver runs (mirrors the original message-driven flow).
class GaitReceiver final : public SolverSynchronizedModule {
 public:
  explicit GaitReceiver(std::shared_ptr<GaitSchedule> gaitSchedule);

  // Load "<gaitName>" (e.g. "trot") from a gait.info-style file and request it.
  void setGait(const std::string& gaitFile, const std::string& gaitName, bool verbose = false);

  void requestGait(const ModeSequenceTemplate& gait);

  void preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& initState,
                    const ReferenceManagerInterface& referenceManager) override;

  void postSolverRun(const PrimalSolution& primalSolution) override { (void)primalSolution; }

 private:
  std::shared_ptr<GaitSchedule> gaitSchedule_;
  std::mutex mutex_;
  ModeSequenceTemplate receivedGait_{std::vector<scalar_t>{0.0, 1.0}, {ModeNumber::STANCE}};
  bool gaitUpdated_ = false;
};

}  // namespace legged
