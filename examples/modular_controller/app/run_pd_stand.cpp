// Standalone modular-controller example app:
//   MuJoCo platform layer (MujocoSim/MujocoViewer)  <-->  pure algorithm module (example_controller)
// This project is self-contained under examples/modular_controller and does not use the
// parent repository's src/ or apps/ code. Only Eigen, MuJoCo and optional GLFW are linked.
// Run: ./examples/modular_controller/build/run_pd_stand <steps> [kp] [kd] [view]
#include <example_controller/JointPdStandController.h>

#include <sim/MujocoSim.h>
#ifdef MODULAR_WITH_VIEWER
#include <sim/MujocoViewer.h>
#endif

#include <Eigen/Dense>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <stdexcept>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace legged;
using namespace legged::example;

namespace {

// Minimal reader for the defaultJointState block of reference.info:
//   defaultJointState
//   {
//      (0,0)  -0.20   ; LF_HAA
//      ...
//   }
Eigen::VectorXd loadDefaultJointState(const std::string& refFile, int expectedSize) {
  std::ifstream in(refFile);
  if (!in) {
    throw std::runtime_error("Cannot open reference file: " + refFile);
  }
  Eigen::VectorXd q = Eigen::VectorXd::Zero(expectedSize);
  std::string line;
  bool inBlock = false;
  int found = 0;
  while (std::getline(in, line)) {
    if (!inBlock) {
      if (line.find("defaultJointState") != std::string::npos) {
        inBlock = true;
      }
      continue;
    }
    const auto lparen = line.find('(');
    const auto comma = line.find(',', lparen == std::string::npos ? 0 : lparen);
    const auto rparen = line.find(')', comma == std::string::npos ? 0 : comma);
    if (lparen != std::string::npos && comma != std::string::npos && rparen != std::string::npos) {
      const int idx = std::stoi(line.substr(lparen + 1, comma - lparen - 1));
      const double value = std::stod(line.substr(rparen + 1));
      if (idx >= 0 && idx < expectedSize) {
        q(idx) = value;
        ++found;
      }
      continue;
    }
    if (line.find('}') != std::string::npos) {
      break;
    }
  }
  if (found != expectedSize) {
    throw std::runtime_error("defaultJointState parse error in " + refFile + " (found " +
                             std::to_string(found) + " of " + std::to_string(expectedSize) + ")");
  }
  return q;
}

double rpyFromQuatRad(double qw, double qx, double qy, double qz, int which) {
  const Eigen::Quaterniond q(qw, qx, qy, qz);
  const Eigen::Matrix3d R = q.toRotationMatrix();
  const double roll = std::atan2(R(2, 1), R(2, 2));
  const double pitch = std::asin(-std::max(-1.0, std::min(1.0, R(2, 0))));
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  return which == 0 ? yaw : (which == 1 ? pitch : roll);
}

void redirectOutputToLog(const std::string& projectDir, const std::string& prefix) {
  const std::string logDir = projectDir + "/log";
  std::error_code ec;
  std::filesystem::create_directories(logDir, ec);
  const std::time_t tt = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm{};
  localtime_r(&tt, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
  const std::string logName = prefix + "_" + std::string(buf) + ".log";
  const std::string logPath = logDir + "/" + logName;
  std::cerr << "[run_pd_stand] All output is logged to " << logPath << std::endl;
  std::error_code symEc;
  std::filesystem::remove(logDir + "/latest.log", symEc);
  std::filesystem::create_directory_symlink(logName, logDir + "/latest.log", symEc);
  const int fd = ::open(logPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
  if (fd >= 0) {
    ::dup2(fd, STDOUT_FILENO);
    ::dup2(fd, STDERR_FILENO);
    if (fd > STDERR_FILENO) ::close(fd);
  }
}

}  // namespace

int main(int argc, char** argv) {
  int steps = 2500;
  double kp = 40.0, kd = 1.5;
  bool useViewer = false;
  std::vector<std::string> positional;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "view" || arg == "viewer") {
      useViewer = true;
    } else {
      positional.push_back(arg);
    }
  }
  if (!positional.empty()) steps = std::stoi(positional[0]);
  if (positional.size() > 1) kp = std::stod(positional[1]);
  if (positional.size() > 2) kd = std::stod(positional[2]);

  const std::string projectDir = MODULAR_CONTROLLER_SOURCE_DIR;
  redirectOutputToLog(projectDir, "run_pd_stand");

  const std::string refFile = projectDir + "/config/a1/reference.info";
  const std::string mjcfFile = projectDir + "/config/assets/a1.xml";
  const std::vector<std::string> jointNames{"LF_HAA", "LF_HFE", "LF_KFE", "LH_HAA", "LH_HFE", "LH_KFE",
                                             "RF_HAA", "RF_HFE", "RF_KFE", "RH_HAA", "RH_HFE", "RH_KFE"};

  // ---- Configuration / robot defaults (local copy of reference.info) ----
  const Eigen::VectorXd defaultJointPosition = loadDefaultJointState(refFile, 12);

  // ---- Platform layer: MuJoCo simulation (+ optional native viewer) ----
  MujocoSim sim(mjcfFile, jointNames, 0.3208);
  sim.reset(defaultJointPosition);
  const double dt = sim.timestep();
#ifdef MODULAR_WITH_VIEWER
  std::unique_ptr<MujocoViewer> viewer;
  if (useViewer) viewer = std::make_unique<MujocoViewer>(sim.modelPtr(), sim.dataPtr(), mjcfFile);
#endif

  // ---- Pure algorithm module: configured only through its own config struct ----
  JointPdStandConfig config;
  config.defaultJointPosition = defaultJointPosition;
  config.kp = kp;
  config.kd = kd;
  JointPdStandController controller(config);

  auto makeObservation = [&](double t) {
    Observation obs;
    obs.time = t;
    obs.jointPosition = sim.jointPositions();
    obs.jointVelocity = sim.jointVelocities();
    const ImuData imu = sim.imu();
    obs.baseOrientation = imu.orientation;
    obs.gyroBody = imu.angularVelocity;
    obs.accelBody = imu.linearAcceleration;
    const std::vector<bool> contacts = sim.contacts(jointNames);
    for (size_t i = 0; i < obs.contacts.size() && i < contacts.size(); ++i) obs.contacts[i] = contacts[i];
    return obs;
  };

  controller.reset(makeObservation(0.0));
  double maxAbsTorque = 0.0;
  const auto wallStart = std::chrono::steady_clock::now();
  auto nextRenderTime = wallStart;

  for (int step = 0; (steps <= 0 || step < steps); ++step) {
    const double time = step * dt;
    const auto targetTime = wallStart + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                             std::chrono::duration<double>(time));
    if (std::chrono::steady_clock::now() > targetTime + std::chrono::milliseconds(50)) {
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    } else {
      std::this_thread::sleep_until(targetTime);
    }

    // 1) sensor preprocessing -> Observation -> controller.update() -> ControlCommand
    const Observation observation = makeObservation(time);
    const ControlCommand command = controller.update(observation, dt);

    // 2) platform layer applies command and steps physics
    Eigen::VectorXd tauCommand = command.jointTorque;
    for (int i = 0; i < tauCommand.size(); ++i) {
      tauCommand(i) = std::clamp(tauCommand(i), -config.torqueLimit, config.torqueLimit);
      maxAbsTorque = std::max(maxAbsTorque, std::abs(tauCommand(i)));
    }
#ifdef MODULAR_WITH_VIEWER
    if (viewer) {
      auto lk = viewer->lock();
      sim.setJointTorques(tauCommand);
      sim.step();
    } else
#endif
    {
      sim.setJointTorques(tauCommand);
      sim.step();
    }

#ifdef MODULAR_WITH_VIEWER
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
      const Eigen::Quaterniond q = sim.baseOrientation();
      const auto contacts = sim.contacts(jointNames);
      std::cout << "[run_pd_stand] t=" << time << " base=(" << p.x() << ", " << p.y() << ", " << p.z()
                << ") pitch=" << rpyFromQuatRad(q.w(), q.x(), q.y(), q.z(), 1)
                << " roll=" << rpyFromQuatRad(q.w(), q.x(), q.y(), q.z(), 2)
                << " contacts=" << contacts[0] << contacts[1] << contacts[2] << contacts[3]
                << " max|tau|=" << maxAbsTorque << std::endl;
    }

    // Minimal safety guard: stop if base drops or flips.
    if (step > 100 && (sim.basePosition().z() < 0.17 ||
                       std::abs(rpyFromQuatRad(sim.baseOrientation().w(), sim.baseOrientation().x(),
                                               sim.baseOrientation().y(), sim.baseOrientation().z(), 1)) > 1.2)) {
      std::cerr << "[run_pd_stand] Safety guard triggered at t=" << time << ", stopping." << std::endl;
      break;
    }
  }
  std::cout << "[run_pd_stand] Done." << std::endl;
  return 0;
}
