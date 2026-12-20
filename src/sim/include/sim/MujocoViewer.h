#pragma once

#include <memory>
#include <mutex>
#include <string>

#include <mujoco/mujoco.h>

namespace legged {

// Wrapper around MuJoCo's native `simulate` UI (libmujoco_simulate) in passive mode:
// gives the full native MuJoCo window (menus, left/right panels, model tree,
// rendering/visualization options, help), while our own control loop owns mjModel/mjData.
class MujocoViewer {
 public:
  MujocoViewer(mjModel* model, mjData* data, const std::string& filename = "");
  ~MujocoViewer();

  MujocoViewer(const MujocoViewer&) = delete;
  MujocoViewer& operator=(const MujocoViewer&) = delete;

  // Push the latest mjData/mjModel state to the viewer (call at display rate, e.g. 60 Hz).
  // Also kept under the old name render() for compatibility.
  void sync();
  void render() { sync(); }

  bool shouldClose() const;
  void close();

  // Lock the viewer mutex while stepping physics (prevents races with UI interactions).
  std::unique_lock<std::recursive_mutex> lock();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace legged
