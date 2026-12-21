// Thin reference app for the full modular locomotion stack.
// All control/estimation/planning logic lives in src/legged_controller/LeggedControllerCore
// (OCS2 NMPC + pinocchio/coal + Eigen/estimation + qpOASES WBC); this app only does
// CLI/logging, MuJoCo platform I/O, optional native viewer and safety/cleanup.
#include <legged_controller/LeggedControllerCore.h>

#include <ocs2_core/misc/LoadData.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <sim/MujocoSim.h>
#ifdef LEGGED_MUJOCO_WITH_VIEWER
#include <sim/MujocoViewer.h>
#endif

using namespace legged;

namespace {

Eigen::Vector3d rpyFromQuat(const Eigen::Quaterniond& q) {
  const Eigen::Matrix3d R = q.toRotationMatrix();
  const double roll = std::atan2(R(2, 1), R(2, 2));
  const double pitch = std::asin(-std::max(-1.0, std::min(1.0, R(2, 0))));
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  return Eigen::Vector3d(yaw, pitch, roll);
}

}  // namespace

int main(int argc, char** argv) {
  int steps = 2500;  // 5s at 500Hz; <=0 runs until viewer closes
  std::vector<std::string> positional;
  bool useGroundTruth = false;
  bool useViewer = false;
  bool useHierarchicalWbc = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "gt") {
      useGroundTruth = true;
    } else if (arg == "view" || arg == "viewer") {
      useViewer = true;
    } else if (arg == "hier" || arg == "hierarchical") {
      useHierarchicalWbc = true;
    } else {
      positional.push_back(arg);
    }
  }
  if (!positional.empty()) steps = std::stoi(positional[0]);
  const std::string gaitName = positional.size() > 1 ? positional[1] : "";
  Eigen::Vector4d cmdVel = Eigen::Vector4d::Zero();
  if (positional.size() > 2) cmdVel(0) = std::stod(positional[2]);
  if (positional.size() > 3) cmdVel(1) = std::stod(positional[3]);
  if (positional.size() > 4) cmdVel(3) = std::stod(positional[4]);

  const std::string projectDir = LEGGED_MUJOCO_SOURCE_DIR;
  const std::string logDir = projectDir + "/log";
  const std::string sqpLogDir = logDir + "/sqp";
  const std::string cppadDir = logDir + "/cppad/a1";
  std::error_code ec;
  std::filesystem::create_directories(sqpLogDir, ec);
  std::filesystem::create_directories(cppadDir, ec);

  const std::time_t tt = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm{};
  localtime_r(&tt, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
  const std::string runLogName = "run_sim_" + std::string(buf) + ".log";
  const std::string runLogPath = logDir + "/" + runLogName;
  std::cerr << "[run_sim] All output is logged to " << runLogPath << " (symlink: " << logDir
            << "/latest.log)" << std::endl;
  {
    std::error_code symEc;
    std::filesystem::remove(logDir + "/latest.log", symEc);
    std::filesystem::create_directory_symlink(runLogName, logDir + "/latest.log", symEc);
  }
  {
    const int fd = ::open(runLogPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
      ::dup2(fd, STDOUT_FILENO);
      ::dup2(fd, STDERR_FILENO);
      if (fd > STDERR_FILENO) ::close(fd);
    }
  }

  const std::string taskFile = projectDir + "/config/a1/task.info";
  const std::string refFile = projectDir + "/config/a1/reference.info";
  const std::string urdfFile = projectDir + "/config/assets/a1.urdf";
  const std::string gaitFile = projectDir + "/config/a1/gait.info";
  const std::string mjcfFile = projectDir + "/config/assets/a1.xml";
  const std::vector<std::string> jointNames{"LF_HAA", "LF_HFE", "LF_KFE", "LH_HAA", "LH_HFE", "LH_KFE",
                                             "RF_HAA", "RF_HFE", "RF_KFE", "RH_HAA", "RH_HFE", "RH_KFE"};

  // ---- Configuration / robot model reuse ----
  Eigen::VectorXd defaultJointAngles = Eigen::VectorXd::Zero(12);
  ocs2::loadData::loadEigenMatrix(refFile, "defaultJointState", defaultJointAngles);

  // ---- Platform layer ----
  MujocoSim sim(mjcfFile, jointNames, 0.3208);
  sim.reset(defaultJointAngles);
  const double dt = sim.timestep();
#ifdef LEGGED_MUJOCO_WITH_VIEWER
  std::unique_ptr<MujocoViewer> viewer;
  if (useViewer) viewer = std::make_unique<MujocoViewer>(sim.modelPtr(), sim.dataPtr(), mjcfFile);
#else
  if (useViewer) std::cerr << "[run_sim] 'view' requested but viewer is not built." << std::endl;
#endif

  // ---- Algorithm/controller core (all planners/solvers/estimators/helpers) ----
  LeggedControllerConfig config;
  config.taskFile = taskFile;
  config.referenceFile = refFile;
  config.urdfFile = urdfFile;
  config.gaitFile = gaitFile;
  config.cppadDir = cppadDir;
  config.sqpLogDir = sqpLogDir + "/";
  config.useGroundTruth = useGroundTruth;
  config.useHierarchicalWbc = useHierarchicalWbc;
  config.initialGait = gaitName;
  LeggedControllerCore core(config);
  core.setCmdVel(cmdVel);

  auto makeObservation = [&](double time) {
    Observation obs;
    obs.time = time;
    obs.jointPosition = sim.jointPositions();
    obs.jointVelocity = sim.jointVelocities();
    const ImuData imu = sim.imu();
    obs.baseOrientation = imu.orientation;
    obs.gyroBody = imu.angularVelocity;
    obs.accelBody = imu.linearAcceleration;
    const std::vector<bool> contacts = sim.contacts(jointNames);
    for (size_t i = 0; i < obs.contacts.size() && i < contacts.size(); ++i) obs.contacts[i] = contacts[i];
    obs.hasBaseGroundTruth = true;
    obs.basePosition = sim.basePosition();
    obs.baseLinearVelocity = sim.baseLinearVelocity();
    return obs;
  };

  core.reset(makeObservation(0.0), dt);
  const size_t actuatedDofNum = sim.jointPositions().size();

  double maxAbsTorque = 0.0;
  const auto wallStart = std::chrono::steady_clock::now();
  auto nextRenderTime = wallStart;
  for (int step = 0; (steps <= 0 || step < steps) && core.isRunning(); ++step) {
    const double time = step * dt;
    const auto targetTime = wallStart + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                             std::chrono::duration<double>(time));
    if (std::chrono::steady_clock::now() > targetTime + std::chrono::milliseconds(50)) {
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    } else {
      std::this_thread::sleep_until(targetTime);
    }

    const Observation obs = makeObservation(time);
    ControlCommand command;
    try {
      command = core.update(obs, dt);
    } catch (const std::exception& e) {
      std::cerr << "[run_sim] " << e.what() << " at t=" << time << ", stopping." << std::endl;
      break;
    }

    // Generic hybrid command semantics: tau = kp*(posDes-q) + kd*(velDes-dq) + ff.
    Eigen::VectorXd tauCmd(actuatedDofNum);
    for (size_t j = 0; j < actuatedDofNum; ++j) {
      const double tau = command.kp * (command.positionDesired(j) - obs.jointPosition(j)) +
                         command.kd * (command.velocityDesired(j) - obs.jointVelocity(j)) + command.jointTorque(j);
      tauCmd(j) = tau;
      maxAbsTorque = std::max(maxAbsTorque, std::abs(tau));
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
        if (viewer->shouldClose()) break;
      }
    }
#endif

    if (step % 250 == 0) {
      const Eigen::Vector3d p = sim.basePosition();
      const Eigen::Vector3d zyx = rpyFromQuat(sim.baseOrientation());
      const auto contacts = sim.contacts(jointNames);
      const auto& state = core.observation().state;
      std::cout << "[run_sim] t=" << time << " base=(" << p.x() << ", " << p.y() << ", " << p.z()
                << ") yaw=" << zyx(0) << " pitch=" << zyx(1) << " roll=" << zyx(2)
                << " est_pos=(" << state(6) << ", " << state(7) << ", " << state(8) << ") contacts="
                << contacts[0] << contacts[1] << contacts[2] << contacts[3] << " max|tau|=" << maxAbsTorque
                << std::endl;
    }
  }
  std::cout << "[run_sim] Done." << std::endl;
  return 0;
}
