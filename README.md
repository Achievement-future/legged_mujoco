# legged_mujoco

ROS-free, workspace-self-contained port of `legged_control` (NMPC + WBC + state estimation)
with OCS2 / pinocchio / coal (hpp-fcl) / qpOASES / BLASFEO / HPIPM / MuJoCo **built entirely
from vendored sources inside this workspace**.

* 迁移过程、资产去向、补丁与第三方库版本：**[docs/MIGRATION.md](docs/MIGRATION.md)**
* 构建/运行/配置/继续开发指南：**[docs/USAGE_DEVELOPMENT.md](docs/USAGE_DEVELOPMENT.md)**
* 运动控制算法开发实践教程（分层、third_party 取舍、源码导览、练习路线）：**[docs/LOCOMOTION_CONTROL_TUTORIAL.md](docs/LOCOMOTION_CONTROL_TUTORIAL.md)**
* 求解器与优化计算基础专题（Eigen/BLASFEO/HPIPM/qpOASES + 可运行 demos）：**[docs/SOLVER_FOUNDATIONS.md](docs/SOLVER_FOUNDATIONS.md)**
* 标准化开发参考（`run_sim.cpp` 逐段讲解 + 模块化开发 SOP + 工程示例）：**[docs/STANDARD_DEV_GUIDE.md](docs/STANDARD_DEV_GUIDE.md)**
* `third_party` 库分层速查：**[third_party/README.md](third_party/README.md)**

```
legged_mujoco/
├── CMakeLists.txt                # plain CMake superbuild (no catkin/ament/colcon/ROS)
├── cmake/Find*.cmake             # de-ROS shims (ament no-ops, internal OCS2 pkgs, Boost, qpOASES)
├── scripts/
│   ├── env.sh                    # source once: sanitize env, PATH, WSLg display / software GL
│   └── build_thirdparty.sh       # source-build all third-party libs into third_party/install
├── third_party/
│   ├── ocs2/                     # ROS-free OCS2 subset (incl. legged_robot, slp, python_interface, assets)
│   ├── src/                      # vendored source snapshots (tracked): Eigen, Boost, urdfdom*, assimp, coal,
│   │                             #   pinocchio, qpOASES, BLASFEO, HPIPM, GLFW, MuJoCo (+mujoco_deps)
│   └── install/                  # workspace-local prefix with compiled libs/headers/CMake configs
├── src/
│   ├── legged_interface/         # NMPC problem formulation (from legged_control)
│   ├── legged_wbc/               # Weighted/Hierarchical WBC (qpOASES)
│   ├── legged_estimation/        # linear KF + ground-truth ("cheater") estimator
│   ├── legged_controller/        # SafetyChecker, TargetTrajectoriesCommand, GaitReceiver, LeggedControllerCore
│   ├── legged_api/               # shared Observation/ControlCommand contracts
│   └── sim/                      # MujocoSim wrapper
├── apps/
│   ├── run_sim.cpp               # thin shell: 500 Hz loop around LeggedControllerCore
│   └── test_hoqp.cpp             # WBC hierarchical-QP test (gtest-free)
├── examples/
│   ├── modular_controller/       # standalone CMake reference project (own contracts/sim copy/config)
│   └── solvers/                  # demo_{eigen,blasfeo,qpoases,hipipm_dense,hipipm_ocp,compare,pinocchio,self_collision}.cpp
├── config/
│   ├── a1/                       # task.info, reference.info, gait.info
│   ├── go1/                      # Go1 params (model conversion needed to switch)
│   └── assets/                   # a1.urdf (xacro), a1.xml (MJCF), ament_prefix link
├── tools/urdf2mjcf.py            # URDF -> MJCF converter (floating base, motors, IMU sensors)
└── docs/
    ├── MIGRATION.md
    └── USAGE_DEVELOPMENT.md
```

## Quick start

```bash
cd legged_mujoco

# 0) Optional: pinned third_party/src source snapshots are tracked in the repo; only run fetch
#    if you removed third_party/src or want to restore it
bash scripts/fetch_thirdparty.sh

# 1) (Once, or if third_party/install is empty) build all third-party libs from sourced snapshots
bash scripts/build_thirdparty.sh

# 2) Build the project
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j4

# 3) Setup environment once per shell (removes /opt/openrobots/ROS lib pollution, adds run_sim to PATH,
#    sets WSLg display vars and LIBGL_ALWAYS_SOFTWARE=1 on WSL)
source scripts/env.sh

# 4) Run
./build/apps/run_sim 2500                   # stand 5 s
./build/apps/run_sim 1500 trot 0 0 0         # trot in place
./build/apps/run_sim 3000 trot 0.3 0 0       # forward 0.3 m/s
./build/apps/run_sim 3000 trot 0.3 0 0 gt    # ground-truth estimator
./build/apps/test_hoqp                       # WBC QP test

# Standalone modular example project (independent CMake build under examples/modular_controller)
cmake -S examples/modular_controller -B examples/modular_controller/build
cmake --build examples/modular_controller/build -j4
./examples/modular_controller/build/run_pd_stand 1500    # PD stand 3 s (append view for GUI)

# Full-stack modular core: run_sim delegates all algorithm/planner/solver logic to LeggedControllerCore
./build/apps/run_sim 3000 trot 0.3 0 0 view
./build/apps/run_sim 1500 hier              # HierarchicalWbc (HoQp/qpOASES) path
# Direct library demos: Eigen/BLASFEO/HPIPM/qpOASES/Pinocchio/coal
cmake --build build -j4 --target demo_eigen demo_blasfeo demo_qpoases demo_hpipm_dense \
  demo_hpipm_ocp demo_compare demo_pinocchio demo_self_collision
# steps=0 runs until the window is closed
./build/apps/run_sim 0 view
```

CLI: `run_sim <steps> [gait] [vx] [vy] [wz] [gt] [view]`
(steps @ 500 Hz; gait names from `config/a1/gait.info`; `gt` enables `FromGroundTruthEstimate`;
`view` opens the native MuJoCo `simulate` UI via `libsimulate.a` in passive mode: full menus,
left/right panels, model tree, rendering options; physics stepping stays in `run_sim`).
The MPC background thread is driven by simulation steps (100 Hz sim time), so video rendering does
not desynchronise MPC from the simulator. The standalone native `simulate` binary is also installed
at `third_party/install/bin/simulate`.

Maintenance helpers:
* `bash scripts/clean_build_cache.sh` removes infrastructure build intermediates
  (`third_party/build`) and strips debug symbols from `third_party/install/lib`, while keeping
  the algorithm build cache (`build/src`, `build/apps`) for fast incremental rebuilds.
* `bash scripts/fetch_thirdparty.sh` restores the pinned third-party source snapshots
  (`third_party/src` is tracked; only bulky `.git` metadata/docs/tests/example assets are excluded).

`scripts/env.sh` can be appended to `~/.bashrc`:
`echo 'source /path/to/legged_mujoco/scripts/env.sh' >> ~/.bashrc`

All runtime output is redirected to `<project>/log/`:
`log/run_sim_<timestamp>.log` (also symlinked as `log/latest.log`), `log/sqp/log_*.txt` (OCS2 SQP log)
and `log/cppad/a1/` (OCS2 CppAD generated-code cache, first run compiles there, requires g++).
The terminal only prints the log file path. Delete `log/cppad/a1` (or set `recompileLibrariesCppAd true`)
to force regeneration after model/OCP changes.

## Verified

* Standing (5 s): base height ≈ 0.330 m, attitude error < 0.05°, contacts `1111`,
  KF height ≈ 0.332 m, SQP ≈ 4.7 ms/solve (100 Hz).
* Trot in place: contacts alternate `1001` (LF+RH) ↔ `0110` (LH+RF).
* Trot forward (`vx=0.3`, 5.5 s): ≈ 1.57 m traveled (avg ≈ 0.33 m/s), height ≈ 0.313 m,
  pitch/roll < 0.02 rad, yaw drift < 0.01 rad, max torque ≈ 21 N·m.
* `test_hoqp`: PASS.
* Native MuJoCo visualization (`view`): full `simulate` UI (menus/panels/model tree); trot works with window too.
* Full source-built runtime isolation:
  `env -i PATH=/usr/bin:/bin ldd build/apps/run_sim | grep -v legged_mujoco` shows only
  compiler runtime libraries (`libstdc++`, `libm`, `libgcc_s`, `libc`, `libgomp`).

## Not migrated (by design / assessment)

* ROS middleware / simulation / hardware layers: `legged_gazebo`, `legged_hw`, `legged_unitree_hw`,
  `legged_controllers` visualizations/launch, `ocs2_msgs`, `ocs2_ros_interfaces`, `ocs2_*_ros`.
* OCS2 research add-ons: `ocs2_mpcnet` (needs onnxruntime + pybind11 + ROS dummy loops + Python
  training; deferred), `ocs2_perceptive_*` (grid_map/ROS perception), `ocs2_raisim` (proprietary sim).
* See `docs/MIGRATION.md` for the full inventory and rationale.
