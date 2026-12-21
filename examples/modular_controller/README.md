# Standalone Modular Controller Example

A self-contained reference project showing the recommended modular control layout:

```
examples/modular_controller/
├── CMakeLists.txt                       # standalone build (Eigen + MuJoCo + optional GLFW only)
├── include/
│   ├── example_controller/
│   │   ├── Observation.h                # platform-agnostic input contract
│   │   ├── ControlCommand.h             # platform-agnostic output contract
│   │   └── JointPdStandController.h     # pure algorithm module (PD stand)
│   └── sim/                             # generic MuJoCo platform layer (local copy)
├── src/
│   ├── JointPdStandController.cpp       # algorithm implementation (Eigen only)
│   ├── MujocoSim.cpp
│   └── MujocoViewer.cpp
├── app/
│   └── run_pd_stand.cpp                 # thin shell: platform I/O + loop + logging
├── config/
│   ├── a1/reference.info                # defaultJointState etc.
│   └── assets/a1.xml                    # MuJoCo MJCF model
└── README.md
```

It does **not** include headers or targets from the parent repository's `src/` or `apps/`.
The only external dependency is the vendored prefix `third_party/install` (MuJoCo, GLFW,
Eigen, `libsimulate.a`) at the repository root; override it with
`-DMODULAR_VENDOR_PREFIX=/path/to/prefix` if needed.

## Build

```bash
# from the repository root; run scripts/build_thirdparty.sh once if third_party/install is missing
cmake -S examples/modular_controller -B examples/modular_controller/build
cmake --build examples/modular_controller/build -j4
```

## Run

```bash
# 3 s stand at 500 Hz (default kp=40, kd=1.5)
./examples/modular_controller/build/run_pd_stand 1500

# custom gains
./examples/modular_controller/build/run_pd_stand 1500 60 2.0

# native MuJoCo simulate window (on WSL source scripts/env.sh first)
./examples/modular_controller/build/run_pd_stand 1500 view
```

Output is redirected to `examples/modular_controller/log/run_pd_stand_<timestamp>.log`
with `latest.log` symlink.

## Using it as a template for a new controller

1. Copy this directory to `examples/<your_project>` (or keep it standalone wherever you like).
2. Replace `JointPdStandController` with your algorithm library; keep `Observation` /
   `ControlCommand` as the only data contract across the platform/algorithm boundary.
3. Swap `app/run_pd_stand.cpp` for your app shell (CLI, logging, MuJoCo I/O, safety guard).
4. Keep the algorithm library free of MuJoCo/GLFW includes so it can be unit-tested and
   reused on real hardware.
