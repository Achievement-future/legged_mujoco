// Standalone (ROS-free) legged_control core loop driven by MuJoCo.
#include <pinocchio/fwd.hpp>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>
#include <unistd.h>
#include <vector>

#include <Eigen/Dense>

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_sqp/SqpMpc.h>

#include <legged_controller/SafetyChecker.h>
#include <legged_controller/GaitReceiver.h>
#include <legged_controller/TargetTrajectoriesCommand.h>
#include <legged_estimation/FromGroundTruthEstimate.h>
#include <legged_estimation/LinearKalmanFilter.h>
#include <legged_interface/LeggedInterface.h>
#include <legged_wbc/WeightedWbc.h>
#include <sim/MujocoSim.h>
#ifdef LEGGED_MUJOCO_WITH_VIEWER
#include <sim/MujocoViewer.h>
#endif

using namespace legged;
using namespace ocs2;
using namespace legged_robot;

namespace {

scalar_t shortestAngularDistance(scalar_t from, scalar_t to) {
  return std::atan2(std::sin(to - from), std::cos(to - from));
}

Eigen::Vector3d rpyFromQuat(const Eigen::Quaterniond& q) {
  // ZYX (yaw, pitch, roll) decomposition, robust near identity.
  const Eigen::Matrix3d R = q.toRotationMatrix();
  const double roll = std::atan2(R(2, 1), R(2, 2));
  const double pitch = std::asin(-std::max(-1.0, std::min(1.0, R(2, 0))));
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  return Eigen::Vector3d(yaw, pitch, roll);
}

}  // namespace

int main(int argc, char** argv) {
  int steps = 2500;  // 5 seconds at 500 Hz; 0 or negative = run until viewer window closes
  std::vector<std::string> positional;
  bool useGroundTruth = false;
  bool useViewer = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "gt") {
      useGroundTruth = true;
    } else if (arg == "view" || arg == "viewer") {
      useViewer = true;
    } else {
      positional.push_back(arg);
    }
  }
  if (!positional.empty()) {
    steps = std::stoi(positional[0]);
  }
  const std::string gaitName = positional.size() > 1 ? positional[1] : "";
  vector_t cmdVel = vector_t::Zero(4);
  if (positional.size() > 2) cmdVel(0) = std::stod(positional[2]);  // vx
  if (positional.size() > 3) cmdVel(1) = std::stod(positional[3]);  // vy
  if (positional.size() > 4) cmdVel(3) = std::stod(positional[4]);  // wz

  const std::string projectDir = LEGGED_MUJOCO_SOURCE_DIR;

  // -------------------------------------------------------------------------
  // Logging: all stdout/stderr output, OCS2 SQP logs and CppAD generated code
  // go under <project_root>/log/ (instead of /tmp or the terminal).
  // -------------------------------------------------------------------------
  const std::string logDir = projectDir + "/log";
  const std::string sqpLogDir = logDir + "/sqp";
  const std::string cppadDir = logDir + "/cppad/a1";
  std::error_code ec;
  std::filesystem::create_directories(sqpLogDir, ec);
  std::filesystem::create_directories(cppadDir, ec);

  auto makeTimestamp = []() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
    localtime_r(&tt, &tm);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    return std::string(buf);
  };
  const std::string stamp = makeTimestamp();
  const std::string runLogName = "run_sim_" + stamp + ".log";
  const std::string runLogPath = logDir + "/" + runLogName;
  std::cerr << "[run_sim] All output is logged to " << runLogPath
            << " (symlink: " << logDir << "/latest.log)" << std::endl;
  {
    std::error_code symEc;
    const std::string latestPath = logDir + "/latest.log";
    std::filesystem::remove(latestPath, symEc);
    std::filesystem::create_directory_symlink(runLogName, latestPath, symEc);
  }
  {
    const int fd = ::open(runLogPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
      ::dup2(fd, STDOUT_FILENO);
      ::dup2(fd, STDERR_FILENO);
      if (fd > STDERR_FILENO) ::close(fd);
    } else {
      std::cerr << "[run_sim] Failed to open log file '" << runLogPath << "': " << std::strerror(errno)
                << " (continuing with terminal output)" << std::endl;
    }
  }

  const std::string taskFile = projectDir + "/config/a1/task.info";
  const std::string refFile = projectDir + "/config/a1/reference.info";
  const std::string urdfFile = projectDir + "/config/assets/a1.urdf";
  const std::string mjcfFile = projectDir + "/config/assets/a1.xml";

  const std::vector<std::string> jointNames{"LF_HAA", "LF_HFE", "LF_KFE", "LH_HAA", "LH_HFE", "LH_KFE",
                                             "RF_HAA", "RF_HFE", "RF_KFE", "RH_HAA", "RH_HFE", "RH_KFE"};

  // -------------------------------------------------------------------------
  // OCS2 NMPC setup
  // -------------------------------------------------------------------------
  auto leggedInterface = std::make_shared<LeggedInterface>(taskFile, urdfFile, refFile);
  leggedInterface->setModelFolderCppAd(cppadDir);
  leggedInterface->setSqpLogFilePath(sqpLogDir + "/");
  leggedInterface->setupOptimalControlProblem(taskFile, urdfFile, refFile, false);

  auto mpc = std::make_shared<SqpMpc>(leggedInterface->mpcSettings(), leggedInterface->sqpSettings(),
                                      leggedInterface->getOptimalControlProblem(), leggedInterface->getInitializer());
  mpc->getSolverPtr()->setReferenceManager(leggedInterface->getReferenceManagerPtr());

  auto gaitSchedule = leggedInterface->getSwitchedModelReferenceManagerPtr()->getGaitSchedule();
  auto gaitReceiver = std::make_shared<GaitReceiver>(gaitSchedule);
  mpc->getSolverPtr()->addSynchronizedModule(gaitReceiver);
  TargetTrajectoriesCommand targetCommand(taskFile, refFile);

  auto rbdConversions = std::make_shared<CentroidalModelRbdConversions>(leggedInterface->getPinocchioInterface(),
                                                                        leggedInterface->getCentroidalModelInfo());
  const CentroidalModelInfo centroidalModelInfo = leggedInterface->getCentroidalModelInfo();
  CentroidalModelPinocchioMapping pinocchioMapping(centroidalModelInfo);
  auto eeKinematicsPtr = std::make_shared<PinocchioEndEffectorKinematics>(
      leggedInterface->getPinocchioInterface(), pinocchioMapping, leggedInterface->modelSettings().contactNames3DoF);

  auto mpcMrtInterface = std::make_shared<MPC_MRT_Interface>(*mpc);
  mpcMrtInterface->initRollout(&leggedInterface->getRollout());

  // -------------------------------------------------------------------------
  // State estimation & WBC
  // -------------------------------------------------------------------------
  std::shared_ptr<StateEstimateBase> stateEstimate;
  std::shared_ptr<FromGroundTruthEstimate> groundTruthEstimate;
  if (useGroundTruth) {
    groundTruthEstimate = std::make_shared<FromGroundTruthEstimate>(
        leggedInterface->getPinocchioInterface(), centroidalModelInfo, *eeKinematicsPtr);
    stateEstimate = groundTruthEstimate;
  } else {
    auto kalman = std::make_shared<KalmanFilterEstimate>(leggedInterface->getPinocchioInterface(), centroidalModelInfo,
                                                         *eeKinematicsPtr);
    kalman->loadSettings(taskFile, false);
    stateEstimate = kalman;
  }

  auto wbc = std::make_shared<WeightedWbc>(leggedInterface->getPinocchioInterface(), centroidalModelInfo, *eeKinematicsPtr);
  wbc->loadTasksSetting(taskFile, false);

  auto safetyChecker = std::make_shared<SafetyChecker>(centroidalModelInfo);

  // -------------------------------------------------------------------------
  // MuJoCo simulation
  // -------------------------------------------------------------------------
  Eigen::VectorXd defaultJointAngles(centroidalModelInfo.actuatedDofNum);
  loadData::loadEigenMatrix(refFile, "defaultJointState", defaultJointAngles);
  MujocoSim sim(mjcfFile, jointNames, 0.3208);
  sim.reset(defaultJointAngles);
  const double dt = sim.timestep();  // 0.002 s -> 500 Hz control loop

#ifdef LEGGED_MUJOCO_WITH_VIEWER
  std::unique_ptr<MujocoViewer> viewer;
  if (useViewer) {
    viewer = std::make_unique<MujocoViewer>(sim.modelPtr(), sim.dataPtr(), mjcfFile);
  }
#else
  if (useViewer) {
    std::cerr << "[run_sim] 'view' requested but this build has no MuJoCo viewer (GLFW not found)." << std::endl;
  }
#endif

  SystemObservation currentObservation;
  vector_t measuredRbdState;
  matrix3_t identityCov = matrix3_t::Identity() * 1e-6;

  auto updateStateEstimation = [&](scalar_t time, scalar_t period) {
    const Eigen::VectorXd jointPos = sim.jointPositions();
    const Eigen::VectorXd jointVel = sim.jointVelocities();
    const std::vector<bool> contactVec = sim.contacts(jointNames);

    contact_flag_t contactFlag{};
    for (size_t i = 0; i < contactFlag.size(); ++i) {
      contactFlag[i] = i < contactVec.size() ? contactVec[i] : false;
    }

    const ImuData imu = sim.imu();
    stateEstimate->updateJointStates(jointPos, jointVel);
    stateEstimate->updateContact(contactFlag);
    stateEstimate->updateImu(imu.orientation, imu.angularVelocity, imu.linearAcceleration, identityCov, identityCov,
                             identityCov);
    if (groundTruthEstimate) {
      const Eigen::Vector3d angVelWorld = imu.orientation * imu.angularVelocity;
      groundTruthEstimate->setGroundTruth(imu.orientation, sim.basePosition(), angVelWorld, sim.baseLinearVelocity());
    }

    measuredRbdState = stateEstimate->update(time, period);
    currentObservation.time += period;
    const scalar_t yawLast = currentObservation.state(9);
    currentObservation.state = rbdConversions->computeCentroidalStateFromRbdModel(measuredRbdState);
    currentObservation.state(9) = yawLast + shortestAngularDistance(yawLast, currentObservation.state(9));
    currentObservation.mode = stateEstimate->getMode();
  };

  // -------------------------------------------------------------------------
  // Startup: mimic LeggedController::starting()
  // -------------------------------------------------------------------------
  currentObservation.state.setZero(centroidalModelInfo.stateDim);
  updateStateEstimation(0.0, dt);
  currentObservation.input.setZero(centroidalModelInfo.inputDim);
  currentObservation.mode = ModeNumber::STANCE;

  TargetTrajectories targetTrajectories({currentObservation.time}, {currentObservation.state}, {currentObservation.input});
  mpcMrtInterface->setCurrentObservation(currentObservation);
  mpcMrtInterface->getReferenceManager().setTargetTrajectories(targetTrajectories);

  std::cout << "[run_sim] Waiting for the initial policy ..." << std::endl;
  while (!mpcMrtInterface->initialPolicyReceived()) {
    mpcMrtInterface->advanceMpc();
    std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / leggedInterface->mpcSettings().mpcDesiredFrequency_));
  }
  std::cout << "[run_sim] Initial policy has been received." << std::endl;

  if (!gaitName.empty() && gaitName != "stance") {
    gaitReceiver->setGait(projectDir + "/config/a1/gait.info", gaitName, false);
  }

  // -------------------------------------------------------------------------
  // MPC background thread, driven by simulation time (every N control steps)
  // so that a slow viewer/rendering cannot desynchronise MPC from the sim clock.
  // -------------------------------------------------------------------------
  std::atomic_bool controllerRunning{true};
  std::mutex mpcMutex;
  std::condition_variable mpcCv;
  bool mpcRequestPending = false;
  bool mpcStop = false;
  std::thread mpcThread([&]() {
    for (;;) {
      {
        std::unique_lock<std::mutex> lock(mpcMutex);
        mpcCv.wait(lock, [&]() { return mpcRequestPending || mpcStop; });
        if (mpcStop && !mpcRequestPending) {
          break;
        }
        mpcRequestPending = false;
      }
      try {
        mpcMrtInterface->advanceMpc();
      } catch (const std::exception& e) {
        std::cerr << "[run_sim] MPC error: " << e.what() << std::endl;
        controllerRunning = false;
      }
    }
  });

  const double mpcFreq = leggedInterface->mpcSettings().mpcDesiredFrequency_;
  const int mpcPeriodSteps = std::max(1, static_cast<int>(std::lround(1.0 / (dt * mpcFreq))));
  auto requestMpcSolve = [&]() {
    {
      std::lock_guard<std::mutex> lock(mpcMutex);
      mpcRequestPending = true;
    }
    mpcCv.notify_one();
  };

  // -------------------------------------------------------------------------
  // Main 500 Hz loop
  // -------------------------------------------------------------------------
  double maxAbsTorque = 0.0;
  const auto wallStart = std::chrono::steady_clock::now();
  auto nextRenderTime = wallStart;
  for (int step = 0; (steps <= 0 || step < steps) && controllerRunning; ++step) {
    const double time = step * dt;
    const auto targetTime = wallStart + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                             std::chrono::duration<double>(time));
    if (std::chrono::steady_clock::now() > targetTime + std::chrono::milliseconds(50)) {
      // running behind real time: resync wall clock to avoid a catch-up burst
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    } else {
      std::this_thread::sleep_until(targetTime);
    }
    updateStateEstimation(time, dt);

    if (cmdVel.head(3).norm() > 1e-6 || std::abs(cmdVel(3)) > 1e-6) {
      leggedInterface->getReferenceManagerPtr()->setTargetTrajectories(
          targetCommand.cmdVelToTargetTrajectories(cmdVel, currentObservation));
    }

    mpcMrtInterface->setCurrentObservation(currentObservation);
    if (step % mpcPeriodSteps == 0) {
      requestMpcSolve();
    }
    mpcMrtInterface->updatePolicy();

    vector_t optimizedState, optimizedInput;
    size_t plannedMode = 0;
    mpcMrtInterface->evaluatePolicy(currentObservation.time, currentObservation.state, optimizedState, optimizedInput, plannedMode);
    currentObservation.input = optimizedInput;

    const vector_t x = wbc->update(optimizedState, optimizedInput, measuredRbdState, plannedMode, dt);
    const vector_t torque = x.tail(centroidalModelInfo.actuatedDofNum);

    const vector_t posDes = centroidal_model::getJointAngles(optimizedState, centroidalModelInfo);
    const vector_t velDes = centroidal_model::getJointVelocities(optimizedInput, centroidalModelInfo);

    if (!safetyChecker->check(currentObservation, optimizedState, optimizedInput)) {
      std::cerr << "[run_sim] Safety check failed at t=" << time << ", stopping." << std::endl;
      break;
    }

    // Mirror LeggedController: setCommand(posDes, velDes, kp=0, kd=3, ff=torque)
    const Eigen::VectorXd jointVel = sim.jointVelocities();
    const Eigen::VectorXd jointPos = sim.jointPositions();
    Eigen::VectorXd tauCmd(centroidalModelInfo.actuatedDofNum);
    for (size_t j = 0; j < centroidalModelInfo.actuatedDofNum; ++j) {
      tauCmd(j) = 3.0 * (velDes(j) - jointVel(j)) + torque(j);
      maxAbsTorque = std::max(maxAbsTorque, std::abs(tauCmd(j)));
    }
#ifdef LEGGED_MUJOCO_WITH_VIEWER
    if (viewer) {
      auto lk = viewer->lock();
      sim.setJointTorques(tauCmd);
      sim.step();
    } else
#endif
    {
      sim.setJointTorques(tauCmd);
      sim.step();
    }

#ifdef LEGGED_MUJOCO_WITH_VIEWER
    if (viewer) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= nextRenderTime) {
        viewer->sync();
        nextRenderTime = now + std::chrono::milliseconds(16);
        if (viewer->shouldClose()) {
          break;
        }
      }
    }
#endif

    if (step % 250 == 0) {
      const Eigen::Vector3d p = sim.basePosition();
      const Eigen::Vector3d zyx = rpyFromQuat(sim.baseOrientation());
      const auto contacts = sim.contacts(jointNames);
      std::cout << "[run_sim] t=" << time << " base=(" << p.x() << ", " << p.y() << ", " << p.z()
                << ") yaw=" << zyx(0) << " pitch=" << zyx(1)
                << " roll=" << zyx(2) << " est_pos=(" << currentObservation.state(6) << ", "
                << currentObservation.state(7) << ", " << currentObservation.state(8) << ") contacts="
                << contacts[0] << contacts[1] << contacts[2] << contacts[3] << " max|tau|=" << maxAbsTorque
                << std::endl;
    }
    (void)jointPos;
  }

  controllerRunning = false;
  {
    std::lock_guard<std::mutex> lock(mpcMutex);
    mpcStop = true;
  }
  mpcCv.notify_one();
  if (mpcThread.joinable()) {
    mpcThread.join();
  }
  std::cout << "[run_sim] Done." << std::endl;
  return 0;
}
