#include "sim/MujocoViewer.h"

#include <chrono>
#include <condition_variable>
#include <stdexcept>
#include <thread>
#include <utility>

#include "glfw_adapter.h"
#include "simulate.h"

namespace legged {

struct MujocoViewer::Impl {
  mjvCamera cam{};
  mjvOption opt{};
  mjvPerturb pert{};
  mjvScene userScn{};
  bool userScnMade = false;
  mujoco::Simulate* sim = nullptr;
  std::thread renderThread;

  std::mutex readyMutex;
  std::condition_variable readyCv;
  bool simCreated = false;
  bool simFailed = false;
  std::string errorMsg;

  ~Impl() {
    if (sim) {
      sim->exitrequest.store(1);
    }
    if (renderThread.joinable()) {
      renderThread.join();
    }
    delete sim;
    sim = nullptr;
    if (userScnMade) {
      mjv_freeScene(&userScn);
    }
  }
};

MujocoViewer::MujocoViewer(mjModel* model, mjData* data, const std::string& filename)
    : impl_(std::make_unique<Impl>()) {
  if (!model || !data) {
    throw std::runtime_error("MujocoViewer: null model/data");
  }
  mjv_defaultCamera(&impl_->cam);
  mjv_defaultOption(&impl_->opt);
  mjv_defaultPerturb(&impl_->pert);

  // The GLFW/OpenGL context must be created, made current, and used on the SAME
  // thread that runs Simulate::RenderLoop(), so do all UI initialization there.
  Impl* impl = impl_.get();
  impl_->renderThread = std::thread([impl, model]() {
    try {
      auto adapter = std::make_unique<mujoco::GlfwAdapter>();
      impl->sim = new mujoco::Simulate(std::move(adapter), &impl->cam, &impl->opt, &impl->pert, /*is_passive=*/true);
      impl->sim->ui0_enable = 1;
      impl->sim->ui1_enable = 1;
      mjv_defaultScene(&impl->userScn);
      mjv_makeScene(model, &impl->userScn, mujoco::Simulate::kMaxGeom);
      impl->userScnMade = true;
      impl->sim->user_scn = &impl->userScn;
    } catch (const std::exception& e) {
      std::lock_guard<std::mutex> lock(impl->readyMutex);
      impl->simFailed = true;
      impl->errorMsg = e.what();
      impl->readyCv.notify_one();
      return;
    }
    {
      std::lock_guard<std::mutex> lock(impl->readyMutex);
      impl->simCreated = true;
      impl->readyCv.notify_one();
    }
    impl->sim->RenderLoop();
  });

  {
    std::unique_lock<std::mutex> lock(impl_->readyMutex);
    impl_->readyCv.wait(lock, [&]() { return impl_->simCreated || impl_->simFailed; });
    if (impl_->simFailed) {
      if (impl_->renderThread.joinable()) impl_->renderThread.join();
      throw std::runtime_error("MujocoViewer: failed to create native MuJoCo window: " + impl_->errorMsg);
    }
  }

  // Load from this (non-render) thread: Load waits for RenderLoop to ingest the model.
  impl_->sim->Load(model, data, filename.c_str());
}

MujocoViewer::~MujocoViewer() {
  impl_.reset();
}

std::unique_lock<std::recursive_mutex> MujocoViewer::lock() {
  return std::unique_lock<std::recursive_mutex>(impl_->sim->mtx);
}

void MujocoViewer::sync() {
  if (impl_ && impl_->sim && impl_->sim->exitrequest.load() == 0) {
    impl_->sim->Sync();
  }
}

bool MujocoViewer::shouldClose() const {
  return !impl_ || !impl_->sim || impl_->sim->exitrequest.load() != 0;
}

void MujocoViewer::close() {
  if (impl_ && impl_->sim) {
    impl_->sim->exitrequest.store(1);
  }
}

}  // namespace legged
