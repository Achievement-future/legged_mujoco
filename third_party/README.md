# third_party 分层说明

> 学习/开发运控算法时只看 **A 类**；B 类只需会用公开 API；C 类完全不用读源码（已由 `scripts/build_thirdparty.sh` 隔离/构建）。
> 详见 `docs/LOCOMOTION_CONTROL_TUTORIAL.md`。

## A 类：核心运控 / 优化理论（需要读源码、会改、会调）

| 路径 | 作用 | 入口/示例 |
|---|---|---|
| `ocs2/ocs2_core`, `ocs2_oc` | OCP 定义（Cost/Constraint/Dynamics/ReferenceManager/Rollout） | `ocs2_oc/include/ocs2_oc/oc_problem/OptimalControlProblem.h`；`ocs2_core/test/`、`ocs2_oc/test/` |
| `ocs2/ocs2_centroidal_model`, `ocs2_pinocchio_interface`, `ocs2_robotic_tools` | 质心模型、Pinocchio 桥、足端运动学、欧拉角工具 | `test/testAnymalCentroidalModel.cpp`、`test/testPinocchioInterface.cpp`、`test/testPinocchioEndEffectorKinematics.cpp` |
| `ocs2/ocs2_legged_robot` | 官方足式机器人示例核心（模型/约束/步态/足端规划） | `src/LeggedRobotInterface.cpp`、`src/dynamics/LeggedRobotDynamicsAD.cpp`、`src/constraint/*`、`test/` |
| `ocs2/ocs2_sqp/ocs2_sqp`, `ocs2/ocs2_slp`, `ocs2/ocs2_ddp`, `ocs2/ocs2_ipm` | 最优控制求解器 | 各自 `test/`；默认用 `SqpMpc` |
| `ocs2/ocs2_mpc` | MPC 包装与实时 MRT 接口 | `include/ocs2_mpc/MPC_MRT_Interface.h` |
| `ocs2/ocs2_self_collision`, `ocs2_sphere_approximation` | 自碰撞距离/球近似 | `ocs2/ocs2_self_collision/src/` |
| `src/pinocchio`（源码） | 刚体运动学/动力学 | `examples/overview-urdf.py`、`examples/collisions.py`、`doc/pinocchio_cheat_sheet.tex`；直接 demo：`../examples/solvers/demo_pinocchio.cpp` |
| `src/coal`（= hpp-fcl 后继） | 碰撞检测后端（经 Pinocchio 供 OCS2 自碰撞使用） | 一般只需知道 `ocs2_pinocchio_interface/collision_compat.h`；直接 demo：`../examples/solvers/demo_self_collision.cpp` |
| 工程自身 `../src/legged_interface`, `../src/legged_wbc`, `../src/legged_estimation`, `../src/legged_controller` | legged_control 核心算法 | 从 `../src/legged_interface/src/LeggedInterface.cpp`、`../src/legged_wbc/src/WbcBase.cpp`、`../src/legged_estimation/src/LinearKalmanFilter.cpp` 开始 |

## B 类：求解器底层 / 数学工具（会用接口即可，不必读源码；基础专题与 demo 见 `../docs/SOLVER_FOUNDATIONS.md` 与 `../examples/solvers/`）

| 路径 | 角色 | 你的交互点 |
|---|---|---|
| `src/qpOASES` | WBC QP 求解器 | `src/legged_wbc` 中的 `HoQp`/`WeightedWbc`（PRIVATE 依赖） |
| `src/blasfeo`, `src/hpipm` | OCS2 SQP QP 的线性代数/求解后端 | 仅通过 OCS2 `ocs2_sqp` 设置；`blasfeo_colcon`/`hpipm_colcon` 封装 |
| `src/eigen` | 线性代数容器/分解 | `ocs2_core/Types.h` 的 `vector_t`/`matrix_t`；基本 Eigen API |
| `ocs2/ocs2_thirdparty/include/{cppad,cppad/cg}` | CppAD/CppADCodeGen（OCS2 自带） | OCS2 的 `*CppAd` 类/AD 接口；通过 `modelFolderCppAd`/`recompileLibrariesCppAd` 控制生成缓存 |

## C 类：构建 / 平台 / 仿真基础设施（不用学，隔离即可）

| 路径 | 角色 | 说明 |
|---|---|---|
| `src/boost_1_85_0` | property_tree/日志/文件系统/线程等 | OCS2 配置解析(`loadData`)与日志底层；算法用 OCS2 API 或自己的配置结构，别直接依赖 Boost |
| `src/urdfdom`, `src/urdfdom_headers`, `src/console_bridge`, `src/tinyxml2`, `src/assimp` | URDF/XML 解析与网格加载 | 被 Pinocchio 封装；你只改 URDF/MJCF |
| `src/glfw` | 窗口/OpenGL 上下文 | 被 `src/sim/src/MujocoViewer.cpp` 封装 |
| `src/mujoco`, `src/mujoco_deps` | 物理仿真 + 原生 simulate UI | 通过 `../src/sim/include/sim/MujocoSim.h`/`MujocoViewer.h` 使用，不改引擎 |
| `ocs2/ocs2_python_interface`, `ocs2/ocs2_robotic_assets`, `ocs2/ocs2_thirdparty` 其他 | 可选工具/资产/AD 头文件 | 按需使用 |

## 版本与构建

* 所有源码放在 `third_party/src`，编译产物统一在 `third_party/install`；
* `scripts/build_thirdparty.sh` 固定版本/选项重复构建，不依赖系统 ROS/robotpkg/APT 算法库；
* 运行/编译前 `source scripts/env.sh` 清理 `/opt/openrobots`、`/opt/ros` 污染并设置显示环境。
