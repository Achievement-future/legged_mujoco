#include "legged_controller/LeggedControllerCore.h"

#include <pinocchio/fwd.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>

#include <Eigen/Dense>

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_legged_robot/common/Types.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_sqp/SqpMpc.h>

#include <legged_controller/GaitReceiver.h>
#include <legged_controller/SafetyChecker.h>
#include <legged_controller/TargetTrajectoriesCommand.h>
#include <legged_estimation/FromGroundTruthEstimate.h>
#include <legged_estimation/LinearKalmanFilter.h>
#include <legged_estimation/StateEstimateBase.h>
#include <legged_interface/LeggedInterface.h>
#include <legged_wbc/HierarchicalWbc.h>
#include <legged_wbc/WeightedWbc.h>

namespace legged {

using namespace ocs2;
using namespace legged_robot;

namespace {
scalar_t shortestAngularDistance(scalar_t from, scalar_t to) {
  return std::atan2(std::sin(to - from), std::cos(to - from));
}

std::string ensureTrailingSlash(std::string path) {
  if (!path.empty() && path.back() != '/') {
    path.push_back('/');
  }
  return path;
}
}  // namespace

struct LeggedControllerCore::Impl {
  explicit Impl(LeggedControllerConfig configIn) : config(std::move(configIn)) {
    // ---- OCS2 planner / optimal control problem ----
    std::error_code ec;
    std::filesystem::create_directories(config.cppadDir, ec);
    config.sqpLogDir = ensureTrailingSlash(config.sqpLogDir);
    std::filesystem::create_directories(config.sqpLogDir, ec);

    leggedInterface = std::make_shared<LeggedInterface>(config.taskFile, config.urdfFile, config.referenceFile);
    leggedInterface->setModelFolderCppAd(config.cppadDir);
    leggedInterface->setSqpLogFilePath(config.sqpLogDir);
    leggedInterface->setupOptimalControlProblem(config.taskFile, config.urdfFile, config.referenceFile, false);

    mpc = std::make_shared<SqpMpc>(leggedInterface->mpcSettings(), leggedInterface->sqpSettings(),
                                   leggedInterface->getOptimalControlProblem(), leggedInterface->getInitializer());
    mpc->getSolverPtr()->setReferenceManager(leggedInterface->getReferenceManagerPtr());

    auto gaitSchedule = leggedInterface->getSwitchedModelReferenceManagerPtr()->getGaitSchedule();
    gaitReceiver = std::make_shared<GaitReceiver>(gaitSchedule);
    mpc->getSolverPtr()->addSynchronizedModule(gaitReceiver);
    targetCommand = std::make_shared<TargetTrajectoriesCommand>(config.taskFile, config.referenceFile);

    rbdConversions = std::make_shared<CentroidalModelRbdConversions>(leggedInterface->getPinocchioInterface(),
                                                                     leggedInterface->getCentroidalModelInfo());
    info = leggedInterface->getCentroidalModelInfo();
    CentroidalModelPinocchioMapping pinocchioMapping(info);
    eeKinematicsPtr = std::make_shared<PinocchioEndEffectorKinematics>(
        leggedInterface->getPinocchioInterface(), pinocchioMapping, leggedInterface->modelSettings().contactNames3DoF);

    mpcMrt = std::make_shared<MPC_MRT_Interface>(*mpc);
    mpcMrt->initRollout(&leggedInterface->getRollout());

    // ---- State estimation (Eigen + Pinocchio) ----
    if (config.useGroundTruth) {
      groundTruthEstimate = std::make_shared<FromGroundTruthEstimate>(
          leggedInterface->getPinocchioInterface(), info, *eeKinematicsPtr);
      stateEstimate = groundTruthEstimate;
    } else {
      auto kalman = std::make_shared<KalmanFilterEstimate>(leggedInterface->getPinocchioInterface(), info,
                                                           *eeKinematicsPtr);
      kalman->loadSettings(config.taskFile, false);
      stateEstimate = kalman;
    }

    // ---- WBC (qpOASES) ----
    if (config.useHierarchicalWbc) {
      wbc = std::make_shared<HierarchicalWbc>(leggedInterface->getPinocchioInterface(), info, *eeKinematicsPtr);
    } else {
      wbc = std::make_shared<WeightedWbc>(leggedInterface->getPinocchioInterface(), info, *eeKinematicsPtr);
    }
    wbc->loadTasksSetting(config.taskFile, false);

    // ---- Safety + reusable trajectory/gait helpers ----
    safetyChecker = std::make_shared<SafetyChecker>(info);
    currentObservation.state.setZero(info.stateDim);
    currentObservation.input.setZero(info.inputDim);
    measuredRbdState = vector_t::Zero(2 * info.generalizedCoordinatesNum);
    identityCov = matrix3_t::Identity() * 1e-6;
  }

  ~Impl() { stopMpcThread(); }

  void stopMpcThread() {
    {
      std::lock_guard<std::mutex> lock(mpcMutex);
      mpcStop = true;
    }
    mpcCv.notify_one();
    if (mpcThread.joinable()) {
      mpcThread.join();
    }
    threadStarted = false;
    running = false;
  }

  void startMpcThread() {
    if (threadStarted) {
      stopMpcThread();
    }
    {
      std::lock_guard<std::mutex> lock(mpcMutex);
      mpcStop = false;
      mpcRequestPending = false;
    }
    running = true;
    threadStarted = true;
    mpcThread = std::thread([this]() {
      for (;;) {
        {
          std::unique_lock<std::mutex> lock(mpcMutex);
          mpcCv.wait(lock, [this]() { return mpcRequestPending || mpcStop; });
          if (mpcStop && !mpcRequestPending) {
            break;
          }
          mpcRequestPending = false;
        }
        try {
          mpcMrt->advanceMpc();
        } catch (const std::exception& e) {
          std::cerr << "[LeggedControllerCore] MPC error: " << e.what() << std::endl;
          running = false;
        }
      }
    });
  }

  void requestMpcSolve() {
    {
      std::lock_guard<std::mutex> lock(mpcMutex);
      mpcRequestPending = true;
    }
    mpcCv.notify_one();
  }

  void updateStateEstimation(const Observation& obs, scalar_t period) {
    const size_t n = info.actuatedDofNum;
    if (obs.jointPosition.size() != static_cast<Eigen::Index>(n) ||
        obs.jointVelocity.size() != static_cast<Eigen::Index>(n)) {
      throw std::invalid_argument("[LeggedControllerCore] Observation joint size mismatch");
    }

    contact_flag_t contactFlag{};
    for (size_t i = 0; i < contactFlag.size(); ++i) {
      contactFlag[i] = i < obs.contacts.size() ? obs.contacts[i] : false;
    }

    stateEstimate->updateJointStates(obs.jointPosition, obs.jointVelocity);
    stateEstimate->updateContact(contactFlag);
    stateEstimate->updateImu(obs.baseOrientation, obs.gyroBody, obs.accelBody, identityCov, identityCov, identityCov);
    if (groundTruthEstimate) {
      if (!obs.hasBaseGroundTruth) {
        throw std::invalid_argument("[LeggedControllerCore] 'gt' estimator requires Observation::hasBaseGroundTruth=true");
      }
      const Eigen::Vector3d angVelWorld = obs.baseOrientation * obs.gyroBody;
      groundTruthEstimate->setGroundTruth(obs.baseOrientation, obs.basePosition, angVelWorld, obs.baseLinearVelocity);
    }

    measuredRbdState = stateEstimate->update(obs.time, period);
    currentObservation.time += period;
    const scalar_t yawLast = currentObservation.state(9);
    currentObservation.state = rbdConversions->computeCentroidalStateFromRbdModel(measuredRbdState);
    currentObservation.state(9) = yawLast + shortestAngularDistance(yawLast, currentObservation.state(9));
    currentObservation.mode = stateEstimate->getMode();
  }

  LeggedControllerConfig config;
  std::shared_ptr<LeggedInterface> leggedInterface;
  std::shared_ptr<SqpMpc> mpc;
  std::shared_ptr<GaitReceiver> gaitReceiver;
  std::shared_ptr<TargetTrajectoriesCommand> targetCommand;
  std::shared_ptr<CentroidalModelRbdConversions> rbdConversions;
  CentroidalModelInfo info;
  std::shared_ptr<PinocchioEndEffectorKinematics> eeKinematicsPtr;
  std::shared_ptr<MPC_MRT_Interface> mpcMrt;
  std::shared_ptr<StateEstimateBase> stateEstimate;
  std::shared_ptr<FromGroundTruthEstimate> groundTruthEstimate;
  std::shared_ptr<WbcBase> wbc;
  std::shared_ptr<SafetyChecker> safetyChecker;

  SystemObservation currentObservation;
  vector_t measuredRbdState;
  matrix3_t identityCov;
  Eigen::Vector4d cmdVel = Eigen::Vector4d::Zero();
  double dt = 0.002;
  double mpcFreq = 100.0;
  int mpcPeriodSteps = 5;
  long stepIndex = 0;

  std::atomic_bool running{false};
  std::thread mpcThread;
  std::mutex mpcMutex;
  std::condition_variable mpcCv;
  bool mpcRequestPending = false;
  bool mpcStop = false;
  bool threadStarted = false;
};

LeggedControllerCore::LeggedControllerCore(LeggedControllerConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

LeggedControllerCore::~LeggedControllerCore() = default;

void LeggedControllerCore::reset(const Observation& initialObservation, double dt) {
  auto& impl = *impl_;
  impl.stopMpcThread();
  impl.dt = dt;
  impl.mpcFreq = impl.leggedInterface->mpcSettings().mpcDesiredFrequency_;
  impl.mpcPeriodSteps = std::max(1, static_cast<int>(std::lround(1.0 / (dt * impl.mpcFreq))));
  impl.stepIndex = 0;

  // Initial observation: state zero -> estimator update -> input zero -> STANCE.
  impl.currentObservation.state.setZero(impl.info.stateDim);
  impl.currentObservation.time = 0.0;
  impl.updateStateEstimation(initialObservation, dt);
  impl.currentObservation.input.setZero(impl.info.inputDim);
  impl.currentObservation.mode = ModeNumber::STANCE;

  TargetTrajectories targetTrajectories({impl.currentObservation.time}, {impl.currentObservation.state},
                                        {impl.currentObservation.input});
  impl.mpcMrt->setCurrentObservation(impl.currentObservation);
  impl.mpcMrt->getReferenceManager().setTargetTrajectories(targetTrajectories);

  std::cout << "[LeggedControllerCore] Waiting for the initial policy ..." << std::endl;
  while (!impl.mpcMrt->initialPolicyReceived()) {
    impl.mpcMrt->advanceMpc();
    std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / impl.mpcFreq));
  }
  std::cout << "[LeggedControllerCore] Initial policy has been received." << std::endl;

  if (!impl.config.initialGait.empty() && impl.config.initialGait != "stance") {
    impl.gaitReceiver->setGait(impl.config.gaitFile, impl.config.initialGait, false);
  }
  impl.startMpcThread();
}

ControlCommand LeggedControllerCore::update(const Observation& observation, double dt) {
  auto& impl = *impl_;
  if (!impl.running.load()) {
    throw std::runtime_error("[LeggedControllerCore] update() called while not running");
  }
  impl.dt = dt;
  impl.updateStateEstimation(observation, dt);

  if (impl.cmdVel.head<3>().norm() > 1e-6 || std::abs(impl.cmdVel(3)) > 1e-6) {
    impl.leggedInterface->getReferenceManagerPtr()->setTargetTrajectories(
        impl.targetCommand->cmdVelToTargetTrajectories(impl.cmdVel, impl.currentObservation));
  }

  impl.mpcMrt->setCurrentObservation(impl.currentObservation);
  if (impl.stepIndex % impl.mpcPeriodSteps == 0) {
    impl.requestMpcSolve();
  }
  impl.mpcMrt->updatePolicy();

  vector_t optimizedState, optimizedInput;
  size_t plannedMode = 0;
  impl.mpcMrt->evaluatePolicy(impl.currentObservation.time, impl.currentObservation.state, optimizedState,
                              optimizedInput, plannedMode);
  impl.currentObservation.input = optimizedInput;

  const vector_t x = impl.wbc->update(optimizedState, optimizedInput, impl.measuredRbdState, plannedMode, dt);
  const vector_t torque = x.tail(impl.info.actuatedDofNum);
  const vector_t posDes = centroidal_model::getJointAngles(optimizedState, impl.info);
  const vector_t velDes = centroidal_model::getJointVelocities(optimizedInput, impl.info);

  if (!impl.safetyChecker->check(impl.currentObservation, optimizedState, optimizedInput)) {
    impl.running = false;
    throw std::runtime_error("[LeggedControllerCore] Safety check failed");
  }
  ++impl.stepIndex;

  ControlCommand command;
  command.jointTorque = torque;
  command.positionDesired = posDes;
  command.velocityDesired = velDes;
  // Mirror original LeggedController + LeggedHWSim hybrid command: kp=0, kd=3, ff=WBC torque.
  command.kp = 0.0;
  command.kd = 3.0;
  return command;
}

void LeggedControllerCore::requestGait(const std::string& gaitName) {
  if (impl_->config.gaitFile.empty()) {
    throw std::runtime_error("[LeggedControllerCore] gaitFile is empty; cannot request gait '" + gaitName + "'");
  }
  impl_->gaitReceiver->setGait(impl_->config.gaitFile, gaitName, false);
}

void LeggedControllerCore::setCmdVel(const Eigen::Vector4d& cmdVel) { impl_->cmdVel = cmdVel; }

bool LeggedControllerCore::isRunning() const { return impl_->running.load(); }

const SystemObservation& LeggedControllerCore::observation() const { return impl_->currentObservation; }

}  // namespace legged
