# legged_mujoco 使用与继续开发文档

---

## 1. 环境要求

* Linux x86_64（已在 Ubuntu 22.04 / WSL2 验证）
* 编译器：支持 C++17 的 g++（12 或 11 均可）、CMake ≥ 3.16、make
* Python 3（仅 `tools/urdf2mjcf.py` 和构建脚本辅助，无第三方 pip 依赖）
* **不需要**：ROS1/ROS2、/opt/openrobots、系统 Boost/Eigen/urdfdom/pinocchio/coal/qpOASES/MuJoCo
* `xacro`：仅当你要**重新生成** URDF 时才需要（仓库已经生成好 `config/assets/a1.urdf` 与 `.xml`）

> 本仓库所有第三方库源码在 `third_party/src/`，二进制安装前缀在 `third_party/install/`。
> 不要把本机 `/opt/openrobots` 或 `/opt/ros` 的任何路径加进 `CMAKE_PREFIX_PATH`；
> 顶层 CMake 已主动忽略 `/opt/openrobots`。

---

## 2. 目录结构

```
legged_mujoco/
├── CMakeLists.txt               # 顶层纯 CMake 工程（OCS2 + legged_* + sim + apps）
├── cmake/                       # Find* shim（ament 空宏、OCS2 内部包、Boost、qpOASES）
├── scripts/
│   ├── env.sh                   # source 一次自动配置环境（清理 /opt/openrobots 污染、PATH、WSLg 显示）
│   ├── fetch_thirdparty.sh      # 克隆/下载固定版本第三方源码到 third_party/src（GitHub 克隆后先跑）
│   ├── build_thirdparty.sh      # 一键从 third_party/src 构建所有第三方到 third_party/install
│   └── clean_build_cache.sh     # 清理基础设施中间产物，保留算法侧 build/src、build/apps 缓存
├── third_party/
│   ├── ocs2/                    # OCS2 ROS 无关子集 + legged_robot + assets（已去 ament）
│   ├── src/                     # 所有第三方源码快照（eigen, boost, urdfdom*, coal, assimp,
│   │                            #   pinocchio, qpOASES, blasfeo, hpipm, glfw, mujoco, mujoco_deps）
│   └── install/                 # 第三方编译产物（include/lib/cmake），工作区私有前缀
├── src/
│   ├── legged_interface/        # 原 legged_control/legged_interface（OCP 建模）
│   ├── legged_wbc/              # 原 legged_control/legged_wbc（Hierarchical/Weighted QP）
│   ├── legged_estimation/       # StateEstimateBase / LinearKalmanFilter / FromGroundTruthEstimate
│   ├── legged_api/              # 公共契约 Observation / ControlCommand（header-only）
│   ├── legged_controller/       # SafetyChecker / TargetTrajectoriesCommand / GaitReceiver + LeggedControllerCore
│   └── sim/                     # MujocoSim（加载/状态/接触/力矩）+ MujocoViewer（原生 simulate UI 封装）
├── apps/
│   ├── run_sim.cpp              # 薄壳：500Hz 控制循环 + 100Hz MPC 线程（算法在 LeggedControllerCore）
│   └── test_hoqp.cpp            # WBC HoQp 独立测试（无 gtest）
├── examples/
│   ├── modular_controller/      # 独立参考工程（自带 CMake/契约/平台层拷贝/config，不依赖 src/）
│   └── solvers/                 # Eigen/BLASFEO/HPIPM/qpOASES/Pinocchio/coal 可运行 demo
├── config/
│   ├── a1/                      # task.info / reference.info / gait.info（默认 A1）
│   ├── go1/                     # Go1 参数（待切换模型）
│   └── assets/                  # a1.urdf、a1.xml、ament_prefix 软链、meshes 引用
├── tools/
│   └── urdf2mjcf.py             # URDF→MJCF 转换器（浮基/电机/IMU/接触 primitives）
└── docs/
    ├── MIGRATION.md             # 迁移过程与第三方库源码化说明（必读）
    ├── LOCOMOTION_CONTROL_TUTORIAL.md  # 运动控制算法开发实践教程
    ├── SOLVER_FOUNDATIONS.md    # 求解器/优化计算基础专题 + demo 说明
    ├── STANDARD_DEV_GUIDE.md    # run_sim.cpp 讲解 + 标准化模块化开发流程/工程示例
    └── USAGE_DEVELOPMENT.md     # 本文档
```

---

## 3. 构建

### 3.1 一次性构建第三方（若 `third_party/install` 为空或需重编）

```bash
cd legged_mujoco
# third_party/src 源码随仓库提供；仅当删除/缺失时执行 fetch 恢复
bash scripts/fetch_thirdparty.sh
# 从 third_party/src 源码编译安装到 third_party/install
bash scripts/build_thirdparty.sh
```

清理：`bash scripts/clean_build_cache.sh`（删除 `third_party/build` 基础设施中间产物 + strip 第三方库调试符号；
保留 `build/src`、`build/apps` 等算法侧增量缓存，清理后 `cmake --build build -j4` 仍可快速增量/重链）。

脚本会依次编译安装：Eigen → tinyxml2 → console_bridge → urdfdom_headers → urdfdom →
assimp → Boost → qpOASES → coal → pinocchio → GLFW → MuJoCo 到 `third_party/install`。
约需 10~20 分钟（视 CPU/内存）。说明：

* 全程使用 `-DCMAKE_IGNORE_PREFIX_PATH=/opt/openrobots;/opt/ros`，不读取系统库
* pinocchio 模板编译内存消耗大，脚本默认 `PIN_JOBS=2`；可覆盖 `JOBS=4 PIN_JOBS=2 bash scripts/build_thirdparty.sh`
* Boost 用 `bootstrap.sh + b2` 只编所需组件；脚本随后生成 `BoostConfig.cmake`
* MuJoCo 的 FetchContent 依赖已快照在 `third_party/src/mujoco_deps/`，离线可编

### 3.2 构建主工程

```bash
cd legged_mujoco
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j4
```

> 若你在 ~/.bashrc 里全局 export 了 `CMAKE_PREFIX_PATH=/opt/openrobots`，建议用干净环境编译：
> `env -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PKG_CONFIG_PATH -u PYTHONPATH cmake ...`
> 或先执行下面 §3.3 的 `source scripts/env.sh`，它会自动清理这些变量。

产物：
* `build/apps/run_sim` —— 仿真主程序
* `build/apps/test_hoqp` —— WBC QP 测试
* `build/src/.../liblegged_*.so`、`build/third_party/ocs2/.../libocs2_*.so`

### 3.3 自动初始化环境变量（推荐）

```bash
source scripts/env.sh
```

脚本会：
* 从 `LD_LIBRARY_PATH`/`CMAKE_PREFIX_PATH`/`PKG_CONFIG_PATH`/`PYTHONPATH` 中移除 `/opt/openrobots`、`/opt/ros` 的污染项；
* 把工作区 `third_party/install/lib` 放到 `LD_LIBRARY_PATH` 与 `CMAKE_PREFIX_PATH` 最前；
* 把 `build/apps` 与 `scripts` 加入 `PATH`（所以之后可直接输入 `run_sim ...`，无需 `./build/apps/`）；
* 在 WSL2/WSLg 下自动补全 `DISPLAY`/`WAYLAND_DISPLAY`/`XDG_RUNTIME_DIR`，并默认设置
  `LIBGL_ALWAYS_SOFTWARE=1`（WSLg 默认 D3D12 GL 路径又慢又可能在退出时崩溃，Mesa llvmpipe 稳定）；
* 打印 `[legged_mujoco env]` 提示。

可以把它追加到 `~/.bashrc` 末尾（或在当前终端 `source` 一次）：
```bash
echo 'source /home/future/LearnSpace/dynamic-loco/legged_mujoco/scripts/env.sh' >> ~/.bashrc
```
之后只需要：
```bash
./build/apps/run_sim 2500 view      # 或直接 run_sim 2500 view
```

---

## 4. 运行

### 4.1 CLI 语法

（先 `source scripts/env.sh`，以下用 `run_sim`，等价于 `./build/apps/run_sim`）

```bash
run_sim <steps> [gait] [vx] [vy] [wz] [gt] [view]
```

参数/标志可任意顺序混放（`gt`、`view` 作为独立 token 识别，其余按位置解析）：

| 参数 | 默认 | 含义 |
|---|---|---|
| `steps` | 2500 | 控制循环步数（500Hz，2500 = 5 秒）；**`0` 或负数表示一直运行直到关闭可视化窗口** |
| `gait` | 空（stance 站立） | 步态名（来自 `config/a1/gait.info`）：`stance/trot/standing_trot/flying_trot/pace/...`；`stance` 或空表示不触发步态切换（保持 STANCE） |
| `vx, vy` | 0, 0 | 机体系前向/横向目标速度（m/s），通过 `cmdVelToTargetTrajectories` 连续下发 |
| `wz` | 0 | 偏航角速度（rad/s） |
| `gt` | 无 | 出现则使用真值估计器（`FromGroundTruthEstimate`）代替 KF |
| `view` / `viewer` | 无 | 打开 **MuJoCo 原生 simulate UI**（完整菜单/左右面板/模型树/渲染选项，通过 `libsimulate.a` passive 模式嵌入） |

### 4.2 常用命令

```bash
source scripts/env.sh          # 每个新终端只需执行一次

# 独立模块化示例工程（单独 CMake 配置/编译，PD 站立 3 秒；加 view 打开原生窗口）
cmake -S examples/modular_controller -B examples/modular_controller/build
cmake --build examples/modular_controller/build -j4
./examples/modular_controller/build/run_pd_stand 1500

# 站立 5 秒
./build/apps/run_sim 2500

# 原地 trot（约 1 秒后切换步态）
./build/apps/run_sim 1500 trot 0 0 0

# 前进 0.3 m/s，trot 5.5 秒
./build/apps/run_sim 3000 trot 0.3 0 0

# 使用真值估计器（观察 MPC/WBC 理论上限）
./build/apps/run_sim 3000 trot 0.3 0 0 gt

# 原生 MuJoCo 可视化窗口
./build/apps/run_sim 3000 trot 0.3 0 0 view

# 一直运行直到关闭窗口（例如调参/观察）
./build/apps/run_sim 0 view

# WBC 单测
./build/apps/test_hoqp
```

可视化窗口是 **MuJoCo 原生 `simulate` 界面**（不是简化窗口）：包含顶部菜单（File/Simulation/View/Help）、
左侧 Options/Simulation 面板、右侧 Model/Data 面板与模型树、3D 视图、控制滑块等；物理步进由 `run_sim`
驱动（`Simulate` passive 模式），因此界面里的 Run/Pause/Reset 不接管我们的控制循环，但渲染选项、相机、
模型树、可视化开关都可正常使用。标准鼠标操作：左键拖动旋转、右键拖动平移、中键/滚轮缩放、双击选择物体。
关闭窗口（点击 X）会结束 `run_sim`。如果机器没有显示环境（纯 SSH/无 DISPLAY），不要加 `view`，headless 模式不受影响。
此外 MuJoCo 原生独立程序也被安装到 `third_party/install/bin/simulate`，可直接打开模型查看/试玩。

**首次运行**：OCS2 会为动力学/足端运动学生成 CppAD 代码并调用 g++ 编译到
`log/cppad/a1/`（约十几秒），后续复用缓存。修改 URDF/模型后删除该目录可强制重编。

**环境隔离注意**：若 shell 中 `LD_LIBRARY_PATH` 含 `/opt/openrobots/lib`，动态链接器会优先加载系统同名库
（如系统 libpinocchio/coal/qpOASES），可能导致版本不一致。请使用干净环境：

```bash
env -i PATH=/usr/bin:/bin HOME=$HOME ./build/apps/run_sim 500
```

验证运行时确实只链接工作区库：

```bash
env -i PATH=/usr/bin:/bin ldd build/apps/run_sim | grep -v legged_mujoco
# 只剩 libstdc++/libm/libgcc_s/libc/libgomp 等编译器运行时
```

### 4.3 输出格式

每 250 步（0.5s）打印一行：

```
[run_sim] t=2.5 base=(x, y, z) yaw=.. pitch=.. roll=.. est_pos=(x,y,z) contacts=1111 max|tau|=..
```

* `base`：MuJoCo 真值基座位置（世界系，z 为高度，单位 m）
* `yaw/pitch/roll`：真值姿态（ZYX，rad）
* `est_pos`：估计器输出的基座位置（KF 或 GT）
* `contacts`：四足接触标志，顺序 `LF,LH,RF,RH`（`1001` = LF+RH，`0110` = LH+RF）
* `max|tau|`：到目前为止最大关节指令力矩（N·m）
* 程序退出后 SQS 会打印求解耗时基准（LQ Approximation / Solve QP / Linesearch 等）

---

## 5. 配置文件与参数

`config/a1/` 下三个文件（算法参数与原 legged_control 保持一致）：

### `task.info`
* `centroidalModelType`：0 = FullCentroidalDynamics，1 = SRBD
* `model_settings`：`jointNames`/`contactNames3DoF` 默认在 OCS2 `ModelSettings` 中为 A1 关节与 `LF_FOOT` 等；`modelFolderCppAd`（默认 `log/cppad/a1`）、`recompileLibrariesCppAd`
* `mpc`：`timeHorizon`（默认 1.0s，同时作为 `TargetTrajectoriesCommand` 的 `timeToTarget`）、`mpcDesiredFrequency`（100Hz）
* `ddp` / `sqp` / `ipm`：求解器参数（当前使用 `SqpMpc`）
* `initialState`：初始状态（动量/位姿/关节）
* `Q` / `R`：状态/输入跟踪权重
* `torqueLimitsTask`：WBC/电机力矩限幅（当前 ±33.5 N·m，与 MJCF `ctrlrange` 一致）
* `frictionConeTask`：摩擦系数（0.3）
* `swingLegTask`、`weight`、`swing_trajectory_config`：WBC 摆动腿参数与权重
* `selfCollision`：`collisionLinkPairs`（8 对小腿/足端自碰撞）、`minimumDistance 0.05`、松弛障碍函数参数（依赖 coal/pinocchio 碰撞距离）
* `kalmanFilter`：KF 噪声参数（`footRadius` 必须与 MJCF 足球半径一致=0.02）

### `reference.info`
* `comHeight`、`defaultJointState`（12 维，默认站姿）
* `targetDisplacementVelocity` / `targetRotationVelocity`：cmd_vel 生成目标轨迹的速度参数
* `initialModeSchedule`、`defaultModeSequenceTemplate`：初始步态模式序列

### `gait.info`
* 各步态（`trot` 等）的 `modeSequence`（`LF_RH` 等）与 `switchingTimes`；节点以 `loadModeSequenceTemplate(file, name, verbose)` 加载

### 模型文件 `config/assets/a1.{urdf,xml}`
* `a1.urdf`：给 pinocchio/OCS2 使用（OCS2 从 URDF 解析质心模型、足端 frame、自碰撞几何）
* `a1.xml`：给 MuJoCo 使用（初始化 qpos/接触/力矩/IMU）
* 两者必须保持相同关节名、碰撞几何和物理参数

---

## 6. 代码地图（继续开发入口）

### 6.1 关键类与文件

| 模块 | 文件 | 作用 |
|---|---|---|
| OCP 建模 | `src/legged_interface/src/LeggedInterface.cpp` | `setupOptimalControlProblem` 组装动力学/代价/约束（摩擦锥、零力、零速、法向速度、自碰撞）、初始化器、PreComputation |
| 约束 | `src/legged_interface/src/constraint/*` | `FrictionConeConstraint`、`ZeroForceConstraint`、`NormalVelocityConstraintCppAd`、`ZeroVelocityConstraintCppAd`、`SwingTrajectoryPlanner`、`EndEffectorLinearConstraint` |
| 参考管理 | `src/legged_interface/src/SwitchedModelReferenceManager.cpp`、`src/legged_interface/src/LeggedInterface.cpp::loadGaitSchedule` | 步态调度 + 摆动腿规划 + 目标轨迹 |
| WBC | `src/legged_wbc/src/WbcBase.cpp`、`WeightedWbc.cpp`、`HierarchicalWbc.cpp`、`HoQp.cpp` | 任务 QP；`update(stateDes, inputDes, rbdState, mode, dt)` |
| 状态估计 | `src/legged_estimation/src/LinearKalmanFilter.cpp`、`FromGroundTruthEstimate.cpp` | KF/真值估计，输出 `rbdState` |
| 主循环 | `apps/run_sim.cpp` | 初始化 + MPC 线程（按仿真步触发，100Hz sim 时间）+ 500Hz 更新 + 命令/步态输入 + 可选 viewer |
| MuJoCo 封装 | `src/sim/src/MujocoSim.cpp` | 读取关节/IMU/接触，施加力矩并步进 |
| 可视化窗口 | `src/sim/src/MujocoViewer.cpp` | 封装 MuJoCo 原生 `mujoco::Simulate`（passive 模式，后台渲染线程 + `Sync()`），打开完整 simulate UI |
| 输入转换 | `src/legged_controller/src/TargetTrajectoriesCommand.cpp` | cmd_vel/goal → OCS2 目标轨迹 |
| 步态切换 | `src/legged_controller/src/GaitReceiver.cpp` | 线程安全地请求新步态并在 solver 运行前插入 GaitSchedule |
| 安全层 | `src/legged_controller/include/legged_controller/SafetyChecker.h` | 姿态翻转检查 |

### 6.2 数据流

```
MujocoSim ──q/dq, quat, gyro, acc, contacts──► StateEstimateBase
                                                   │ measuredRbdState
                                                   ▼
LeggedInterface (OCP) ──► SqpMpc ──► MPC_MRT_Interface ──optimizedState/Input──► WeightedWbc
        ▲                                  ▲                                          │ tau(12)
TargetTrajectoriesCommand ──目标轨迹──► ReferenceManager                          ▼
GaitReceiver ──步态模板──► GaitSchedule                         MujocoSim::setJointTorques + step
```

---

## 7. 继续开发指南

### 7.1 添加/修改步态

1. 在 `config/a1/gait.info` 中加一个块，如 `my_trot { modeSequence {...} switchingTimes {...} }`（mode 名使用 `ModeSequenceTemplate.h` 支持的 `STANCE/LF_RH/...`）。
2. 直接运行 `./build/apps/run_sim 3000 my_trot 0.2 0 0`。
3. 若想在运行中多次切换步态，可在 `run_sim` 里调用 `gaitReceiver->setGait(file, "name")`（线程安全，下一次 solver 运行前生效）。

### 7.2 修改速度/目标指令

* 公式在 `TargetTrajectoriesCommand::cmdVelToTargetTrajectories`（与上游 `TargetTrajectoriesPublisher.cpp` 一致）。
* 当前 `run_sim` 在每次循环若 `cmdVel` 非零就重新调用 `setTargetTrajectories`（模拟上游 10-50Hz 的 cmd_vel 刷新）。
* 要做键盘/手柄/脚本控制，可增加一个输入源线程或周期性更新 `cmdVel` 变量；`ReferenceManager` 的 `BufferedValue` 是线程安全的。
* 要支持绝对目标点（goal），使用已有的 `goalToTargetTrajectories(goal6d, observation)` 即可。

### 7.3 切换/扩展 WBC

* 当前用 `WeightedWbc`；`HierarchicalWbc` 已编译在同一库中，把 `run_sim.cpp` 中 `std::make_shared<WeightedWbc>` 换成 `HierarchicalWbc` 即可对比（注意层级任务 QP 行为不同，可能需要重新调权重）。
* 添加新任务：参考 `src/legged_wbc/src/Task.cpp`/`WbcBase.cpp` 中的 `tasks_` 定义（`Task { a_, b_, d_, f_, mu_, rho_ }`），在 `WbcBase::updateDesired` 中追加 `tasks_.push_back(...)`，参数从 `task.info` 读取。
* `./build/apps/test_hoqp` 可作为 `HoQp` 层级 QP 回归测试模板。

### 7.4 替换/扩展状态估计器

* 新估计器继承 `StateEstimateBase`，实现 `vector_t update(scalar_t time, scalar_t period)`，在构造函数中保存 `PinocchioInterface`/`CentroidalModelInfo`/`PinocchioEndEffectorKinematics`。
* `updateJointStates` / `updateContact` / `updateImu` 的数据约定见 §8.2 MIGRATION 文档。
* 若使用 ESKF/EKF 融合 MuJoCo 真值或视觉，可在 `run_sim.cpp` 的 `updateStateEstimation` 中先喂入必要数据。

### 7.5 修改最优控制问题（代价/约束/动力学）

* 入口：`LeggedInterface::setupOptimalControlProblem`；添加约束参考 `problemPtr_->equalityConstraintPtr->add(...)` 或 `stateSoftConstraintPtr->add(...)`。
* 若新增 CppAD 约束/动力学，注意 `task.info` 中 `modelFolderCppAd` 缓存目录和 `recompileLibrariesCppAd`（设为 true 可强制重编；或删除 `log/cppad/a1`）。
* 求解器切换：`run_sim.cpp` 里把 `SqpMpc` 替换为其他 solver 包装（如 DDP/IPM 对应 `ocs2_ddp`/`ocs2_ipm`；`ocs2_slp` 也已编好，可参考其 API 自行封装 MPC 包装类）。

### 7.6 添加新机器人（以 Go1 为例）

1. 生成 URDF：用 `xacro` 渲染 `legged_unitree_description/urdf/robot.xacro robot_type:=go1` 到 `config/assets/go1.urdf`（可复用 `config/assets/ament_prefix` 软链方式；若没有 ROS，可自行用 Python 展开 xacro 或直接使用已有 URDF）。
2. 生成 MJCF：
   `python3 tools/urdf2mjcf.py config/assets/go1.urdf config/assets/go1.xml --name go1 --base-height <按 defaultJointState 正运动学算出的足底高度> --torque-limit 23.7`
3. 复制/确认 `config/go1/{task,reference,gait}.info`（已在仓库中）；检查 `defaultJointState`、`kalmanFilter.footRadius` 与 URDF/XML 足球半径一致、`torqueLimitsTask` 与电机一致、`contactNames3DoF` 为 Go1 足端名字（`FL_FOOT` 等，若变量命名不同需在 `task.info`/`ModelSettings` 及 `run_sim` 的 `jointNames`/`MujocoSim` 足名前缀处同步修改）。
4. 在 `run_sim.cpp` 中把硬编码的 `config/a1/...` 路径/关节列表改为由命令行参数传入（推荐改成 `--robot a1|go1` 配置表）。
5. 确认 `MujocoSim` 构造函数中的足端 geom 前缀列表（当前硬编码 `LF_FOOT/LH_FOOT/RF_FOOT/RH_FOOT`，见 `src/sim/src/MujocoSim.cpp`）。

### 7.7 求解器/数学基础 demo

```bash
source scripts/env.sh
cmake --build build -j4 --target demo_eigen demo_blasfeo demo_qpoases \
                               demo_hpipm_dense demo_hpipm_ocp demo_compare \
                               demo_pinocchio demo_self_collision
./build/examples/demo_eigen
./build/examples/demo_blasfeo
./build/examples/demo_qpoases
./build/examples/demo_hpipm_dense
./build/examples/demo_hpipm_ocp
./build/examples/demo_compare
./build/examples/demo_pinocchio
./build/examples/demo_self_collision
```
详见 `docs/SOLVER_FOUNDATIONS.md`。

### 7.8 可视化与日志

* 已内置：`run_sim ... view` 打开 **MuJoCo 原生 simulate UI**（`MujocoViewer` 封装 `libsimulate.a` 的
  passive 模式）。可在 `MujocoViewer` 上继续加功能，例如通过 `user_scn` 画目标轨迹/接触力箭头、
  用 `Simulate` 的 `newtext`/用户 figure 叠加曲线等（参考 MuJoCo `viewer.py` 的 passive API）。
* 尚未实现（可按需增加）：
  * 在 `run_sim` 内把 `base_pos/zyx/contacts/tau/optimizedState` 写 CSV，用 Python/matplotlib 分析；
  * 轨迹录制/回放（目前 `MujocoSim::reset()` 只复位到默认姿态）；
  * 独立 `simulate` 应用也已随源码构建安装（`third_party/install/bin/simulate`），可直接 `simulate config/assets/a1.xml`。
* 若后续接 ROS2：建议新增 `ros2_control` 控制器的 `update()` 直接把 `run_sim` 主循环迁移过去；**不要改动** `legged_interface/legged_wbc/legged_estimation` 三个核心库（它们无 ROS 依赖）。

---

## 8. 调试与故障排查

| 现象 | 原因/解决 |
|---|---|
| `ldd` 显示 `/opt/openrobots` 库或数值异常 | shell 有 `LD_LIBRARY_PATH=/opt/openrobots/lib` 覆盖了 DT_RPATH。用 `env -i PATH=/usr/bin:/bin HOME=$HOME ...` 运行，或清理 `.bashrc` 中 robotpkg 环境变量 |
| CMake 找到 `/opt/ros` 的 ament/urdfdom | 不要 source ROS；或 `env -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH ... cmake`。顶层已忽略 `/opt/openrobots`；如仍有残留可在 `cmake` 前清 `build/CMakeCache.txt` |
| `Boost::system not found` / `find_package(Boost)` 错 | 确认 `third_party/install/lib/cmake/Boost-1.85.0/BoostConfig.cmake` 存在（`scripts/build_thirdparty.sh` 生成）；删除 `build/` 重新 configure |
| pinocchio 编译被 OOM kill | 减少并行度：`cmake --build third_party/build/pinocchio -j2 --target install`（脚本默认 `PIN_JOBS=2`） |
| CMake 4.x 报 `cmake_minimum_required < 3.5` | 所有 vendored 库已传 `CMAKE_POLICY_VERSION_MINIMUM=3.5`；手工编译旧库时请同样加上 |
| 首次运行很慢 / `Compiling Shared Library` 报错 | 需要 g++；检查 `which g++`。生成目录 `log/cppad/a1` 可删后重生成；无写权限时修改 `task.info` 的 `modelFolderCppAd` |
| 机器人站立塌陷/行走摔倒 | 检查：URDF 与 MJCF 关节限位/inertia 是否一致；`defaultJointState` 与初始 base 高度是否匹配；`torqueLimitsTask`/MJCF `ctrlrange`；摩擦系数与 MuJoCo geom friction；`task.info` 的 `selfCollision` 与 `kalmanFilter` 参数；先用 `gt` 估计器排除估计误差，再看 WBC/SQP benchmark 输出。注意 MPC 线程必须按仿真步触发（当前实现），不要改回墙钟睡眠，否则渲染拖慢时容易失步导致发散 |
| 加了 `view` 但没窗口 / 报 GLFW 初始化失败 | 先 `source scripts/env.sh`（自动配置 DISPLAY/WAYLAND_DISPLAY/XDG_RUNTIME_DIR 与 `LIBGL_ALWAYS_SOFTWARE=1`）；WSL2 需要 WSLg；若 CMake 输出 viewer disabled，先跑 `bash scripts/build_thirdparty.sh` 重新编译 GLFW 与 MuJoCo（含 `MUJOCO_BUILD_SIMULATE=ON` 生成 `libsimulate.a`） |
| 可视化窗口帧率低 / 退出时 segfault | WSLg 默认 D3D12 GL 路径又慢又可能在 GL 销毁时崩溃；`scripts/env.sh` 已默认在 WSL 设置 `LIBGL_ALWAYS_SOFTWARE=1`（Mesa llvmpipe 软渲染，稳定且流畅）。若手动设置了 `LIBGL_ALWAYS_SOFTWARE=0` 请改回 1 |
| 接触标志一直为 0 或不变 | 检查 `MujocoSim` 中足端 geom 名前缀（当前 `<FOOT>_collision_*`，由 `urdf2mjcf.py` 生成）是否匹配 URDF link 名；或接触力阈值 `>0.5N` 调整 |
| 输出坐标/姿态异常 | MuJoCo free joint 四元数为 `w,x,y,z`；Eigen `Quaterniond` 构造为 `(w,x,y,z)`；`rpyFromQuat` 使用 ZYX 分解。自定义传感器接入时保持该约定 |

---

## 9. 回归测试清单

每次修改后建议：

```bash
# 1) WBC QP 单测
./build/apps/test_hoqp

# 2) 站立 5 秒（期望 base_z ~0.33，姿态接近 0，四足接触 1111）
env -i PATH=/usr/bin:/bin HOME=$HOME ./build/apps/run_sim 2500

# 3) 原地 trot（期望接触 1001/0110 交替）
env -i PATH=/usr/bin:/bin HOME=$HOME ./build/apps/run_sim 1500 trot 0 0 0

# 4) 前进 0.3m/s（期望 5.5s 前进约 1.5m，不摔倒）
env -i PATH=/usr/bin:/bin HOME=$HOME ./build/apps/run_sim 3000 trot 0.3 0 0

# 5) 可视化（先 source scripts/env.sh；不带 view 时完全无窗口依赖）
source scripts/env.sh
./build/apps/run_sim 1000 trot 0.3 0 0 view

# 6) 运行时独立于本机库（除编译器运行时外全部指向工作区）
env -i PATH=/usr/bin:/bin ldd build/apps/run_sim | grep -v legged_mujoco
```

---

## 10. 升级/新增第三方依赖

1. 将源码放入 `third_party/src/<name>`（保持版本号记录到 `docs/MIGRATION.md` 表格）。
2. 在 `scripts/build_thirdparty.sh` 中按依赖顺序添加构建步骤（统一使用 `run_cmake_install` + `COMMON_FLAGS`）。
3. 若上游使用 FetchContent，用 `third_party/src/<name>_deps` 快照并传 `-DFETCHCONTENT_SOURCE_DIR_<UPPER>=...`（参考 MuJoCo 步骤）。
4. 顶层 CMake 只通过 `find_package` 从 `third_party/install` 查找；新增依赖请提供/复用 CMake config，或写 `cmake/Find<Name>.cmake`（参考 `FindqpOASES.cmake`）。
5. 修改后从干净 `build/` 重新编译并跑 §9 回归清单。
