#include "legged_controller/GaitReceiver.h"

#include <iostream>

namespace legged {

GaitReceiver::GaitReceiver(std::shared_ptr<GaitSchedule> gaitSchedule)
    : gaitSchedule_(std::move(gaitSchedule)) {}

void GaitReceiver::setGait(const std::string& gaitFile, const std::string& gaitName, bool verbose) {
  requestGait(loadModeSequenceTemplate(gaitFile, gaitName, verbose));
}

void GaitReceiver::requestGait(const ModeSequenceTemplate& gait) {
  std::lock_guard<std::mutex> lock(mutex_);
  receivedGait_ = gait;
  gaitUpdated_ = true;
}

void GaitReceiver::preSolverRun(scalar_t initTime, scalar_t finalTime, const vector_t& /*initState*/,
                                const ReferenceManagerInterface& /*referenceManager*/) {
  if (!gaitUpdated_) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  std::cerr << "[GaitReceiver] Setting new gait after time " << finalTime << "\n" << receivedGait_;
  const scalar_t timeHorizon = finalTime - initTime;
  gaitSchedule_->insertModeSequenceTemplate(receivedGait_, finalTime, finalTime + timeHorizon);
  gaitUpdated_ = false;
}

}  // namespace legged
