# 足式机器人运动控制算法开发实践教程

> 基于 `legged_mujoco`（legged_control + OCS2 + Pinocchio + MuJoCo）。
> 目标：让你把精力集中在**运控算法本身**（观测预处理 → 状态估计/规划 → 控制器 → 仿真器输入），
> 而不是被第三方基础设施拖住；知道每个库该读什么、不该读什么，以及如何开始第一个新算法。

---

## 0. 全局视角：你只需要关心哪一层？

当前 `apps/run_sim.cpp` 是一个完整的**参考 demo**（同时包含“平台适配”和“控制算法装配”两件事）。
以后开发新算法时，推荐始终保持如下分层，**MuJoCo/模型/可视化属于通用组件，不需要重复开发**：

```
┌──────────────────────────────────────────────────────────────────────┐
│ apps/你的应用.cpp   （薄壳：解析参数、实例化 sim + controller、主循环/记录） │
└───────────────▲───────────────────────────────┬──────────────────────┘
                │ Observation                   │ ControlCommand
                │ (关节q/dq, IMU, 接触, 时间)     │ (力矩 或 hybrid q/dq/kp/kd/ff)
┌───────────────┴───────────────────────────────▼──────────────────────┐
│ 你的运控算法层（src/...，不依赖 MuJoCo/ROS/GUI）                          │
│  预处理/状态估计 → 参考轨迹/步态 → NMPC/OCP 或 WBC/策略 → 安全/限幅         │
│  可复用：legged_interface(NMPC)、legged_wbc(WBC)、legged_estimation(KF) │
└───────────────▲───────────────────────────────┬──────────────────────┘
                │ read state/IMU/contact        │ set torque / step
┌───────────────┴───────────────────────────────▼──────────────────────┐
│ 通用平台层（复用，不需要为算法修改）                                       │
│   MujocoSim（物理状态读写/接触/力矩） + MujocoViewer（原生 simulate UI）   │
│   config/assets/a1.urdf + a1.xml（机器人本体/惯量/关节限位/环境/传感器）   │
│   config/a1/{task,reference,gait}.info（任务/步态/权重等参数）           │
└──────────────────────────────────────────────────────────────────────┘
```

`run_sim.cpp` 已经把这条流水线跑通（站立/trot/速度指令/GT 对比/原生窗口/日志）。
你要做的第一步不是重写它，而是**读懂它怎样把上述部件接起来**，然后替换/扩展中间算法层。

---

## 1. `third_party/` 库分组：哪些要学，哪些完全不用管

`third_party/` 下同时存在不同层次的库。**务必把“运控/求解器”与“构建/平台基础设施”分开**：

### A 类：核心运控/优化理论相关（★ 需要读源码、会改、会调）

| 目录 | 是什么 | 你要掌握的部分 | 本地源码/示例入口 |
|---|---|---|---|
| `third_party/ocs2/`（全部 ROS-free 包） | 切换系统最优控制工具箱（OCP 定义 + SQP/SLP/DDP/IPM 求解 + MPC/MRT + 质心模型/足式示例） | 5 个核心抽象：`OptimalControlProblem`、Cost、Constraint、Dynamics、Initializer/ReferenceManager；以及 SQP/SLP 求解器的设置与调试 | 包说明见 §4；测试即最佳示例（95 个 test cpp，见 §4.2） |
| `src/legged_interface/` | legged_control 的足式 NMPC OCP 建模（OCS2 上的定制层） | 质心动力学、摩擦锥/零力/零速/法向速度约束、自碰撞软约束、跟踪代价、摆动腿轨迹、步态调度 | `src/legged_interface/src/LeggedInterface.cpp` 及各 constraint/cost 文件 |
| `src/legged_wbc/` | 全身控制（WBC）QP | `Task{a,b,d,f}` 建模、EOM 约束、摩擦锥、力矩限幅、摆动腿/接触力/基座加速度任务，Weighted/Hierarchical 两种解法 | `src/legged_wbc/src/WbcBase.cpp`、`WeightedWbc.cpp`、`HierarchicalWbc.cpp`、`HoQp.cpp` |
| `src/legged_estimation/` | 状态估计器 | 线性 KF 的变量/量测构造、接触自适应噪声、IMU 预处理、真值对照 | `LinearKalmanFilter.cpp`、`StateEstimateBase.cpp`、`FromGroundTruthEstimate.cpp` |
| `third_party/ocs2/ocs2_centroidal_model/` | 单刚体/全质心动力学模型（状态/输入坐标映射、质心动力学） | 状态 `[h_com, base_pose, q_j]`、输入 `[f_c, dq_j]` 与广义坐标的映射关系，`AccessHelperFunctions.h` 提供读写工具 | `src/FactoryFunctions.cpp`、`src/CentroidalModelRbdConversions.cpp`、`test/testAnymalCentroidalModel.cpp` |
| `third_party/ocs2/ocs2_pinocchio_interface/` | OCS2 ↔ Pinocchio 桥（模型、足端运动学、CppAD 版本） | `PinocchioInterface`、`PinocchioEndEffectorKinematics(CppAd)` 的用法（前向运动学、frame Jacobian、速度） | `include/.../*.h`、`test/testPinocchioInterface.cpp`、`test/testPinocchioEndEffectorKinematics.cpp` |
| `third_party/ocs2/ocs2_legged_robot/` | 官方足式机器人示例核心（ANYmal/A1 通用模型） | 作为 legged_control 的上游范本对照阅读：`LeggedRobotInterface`、`LeggedRobotDynamicsAD`、`SwingTrajectoryPlanner`、`GaitSchedule`、`FootPlanner`、`LeggedRobotInitializer` | `src/LeggedRobotInterface.cpp`、`test/constraint/*` |
| `third_party/ocs2/ocs2_core/`、`ocs2_oc/` | OCP 基础设施（代价/约束/动力学集合、轨迹/rollout/转写） | `ocs2_oc/include/ocs2_oc/oc_problem/OptimalControlProblem.h` 的成员含义；`ReferenceManagerInterface`/`ReferenceManager`、`TargetTrajectories`；`StateInputConstraint`/`Cost`/`SystemDynamicsBase` 接口签名；`TimeTriggeredRollout` | `ocs2_core/test/`（按 cost/constraint/dynamics/integration 分目录）、`ocs2_oc/test/` |
| `third_party/ocs2/ocs2_sqp/ocs2_sqp/`、`ocs2_slp/`、`ocs2_ddp/`、`ocs2_ipm/` | 四种求解器 | 只需了解设置项（步长/精度/迭代数/线程/horizon）和输出；SQP 是当前默认；SLP/PIPG 可作替代实验 | `ocs2_sqp/test/`、`ocs2_slp/test/`、`ocs2_ddp/test/`、`ocs2_ipm/test/` |
| `third_party/ocs2/ocs2_mpc/` | MPC 包装与实时接口 | `SqpMpc`/`SqpSolver`、`MPC_MRT_Interface`（后台求解线程与实时控制线程之间的策略缓冲） | `include/ocs2_mpc/MPC_MRT_Interface.h`、`src/MPC_MRT_Interface.cpp` |
| `third_party/src/pinocchio/` | 刚体运动学/动力学库 | **只需子集**：`buildModel/urdf`、`forwardKinematics`、`updateFramePlacements`、`computeJointJacobians/getFrameJacobian`、`crba/rnea/aba`、质心动量/动力学（见 §3.1） | `examples/overview-urdf.py`、`examples/collisions.py`、`examples/casadi/*.cpp`（概念参考）、`doc/pinocchio_cheat_sheet.tex` |
| `third_party/src/coal/`（hpp-fcl 后继） | 碰撞检测/距离计算 | 知道它通过 Pinocchio 的 Geometry 接口为 `ocs2_self_collision` 提供距离即可；除非要改碰撞算法，不需要读其内部 | `ocs2_pinocchio_interface/include/.../collision_compat.h`、`ocs2_self_collision/` |
| `third_party/ocs2/ocs2_robotic_tools/` | 旋转/欧拉角转换、机器人接口工具 | `RotationTransforms.h`、`RotationDerivativesTransforms.h`、`RobotInterface.h`（被 legged_interface 用到） | `include/ocs2_robotic_tools/common/`、`test/` |

### B 类：求解器底层与数学基础设施（会用接口即可，**不要逐行学**；概念与用法见 `docs/SOLVER_FOUNDATIONS.md` 与 `examples/solvers/`）

| 库 | 实际角色 | 你和它的唯一交互点 | 开发时怎么做 |
|---|---|---|---|
| `third_party/src/qpOASES/` | WBC 的 QP 求解器 | `WeightedWbc.cpp` 里的 `qpOASES::QProblem`（或 `HoQp.cpp`） | 改 WBC 时只写 `Task`、权重/约束矩阵，用 `HoQp` 或 `QProblem` 的 `init/getPrimalSolution` 接口；**不要读 qpOASES 源码** |
| `third_party/src/blasfeo/`、`third_party/src/hpipm/`（由 OCS2 的 `blasfeo_colcon`/`hpipm_colcon` 封装） | OCS2 SQP 子问题（QP）的线性代数/求解后端 | 只间接通过 `ocs2_sqp`/`ocs2_ipm` 的求解设置（`sqp` 段） | 永远不直接 `#include <blasfeo.h>`/`<hpipm.h>`；SQP 慢/发散时调 OCS2 参数、看 `log/sqp/` 日志，不是读 HPIPM |
| `third_party/install` 中的 `Eigen`（`third_party/src/eigen`） | 矩阵/向量容器与分解 | `ocs2_core/Types.h` 暴露的 `vector_t`/`matrix_t`、`Eigen::Quaternion` 等 | 会基本 Eigen 语法、块操作、`.lu().solve` 即可；它不是研究主题 |
| `third_party/ocs2/ocs2_thirdparty/include/{cppad,cppad/cg}` | `CppAD`/`CppADCodeGen` 头文件（OCS2 自带） | OCS2 的 CppAD 模板：`SystemDynamicsBaseAD`、`StateInputConstraintCppAd`、`StateInputCostCppAd` 等 | 只需理解 AD 的输入输出签名/导数自动生成；不用读 CppAD 源码；用 `task.info` 的 `modelFolderCppAd`/`recompileLibrariesCppAd` 控制代码生成 |

### C 类：构建、平台与仿真基础设施（**原则上不需要学**，隔离/复用即可）

| 库/目录 | 角色 | 为什么不用学 |
|---|---|---|
| `third_party/src/boost_1_85_0/`（Boost） | 属性树配置解析（`.info`）、日志、文件系统、线程/序列化 | OCS2 的 `loadData`/日志/CMake 的底层依赖；你的算法代码只需要用 OCS2 的 `loadData::loadPtreeValue` 或自己的配置类，不要直接写 `boost::property_tree`/`boost::filesystem` |
| `third_party/src/{urdfdom,urdfdom_headers,console_bridge,tinyxml2,assimp}` | URDF/XML 解析、网格加载（给 Pinocchio/coal 用） | 完全被 Pinocchio 封装；只改机器人模型文件 URDF/xacro |
| `third_party/src/glfw` + `third_party/src/mujoco`（工程封装在 `src/sim/`） | 物理引擎刚体仿真；原生 `simulate` UI 与窗口/GL 上下文 | 算法开发只需看 `src/sim/include/sim/MujocoSim.h`（读状态/接触、写力矩、step）和 `MujocoViewer.h`（打开/同步窗口）；除非改仿真接口，别碰 MuJoCo C 源码 |
| `third_party/ocs2/ocs2_thirdparty` 其余头文件、`third_party/src/mujoco_deps/*` | MuJoCo 构建期依赖（lodepng/qhull/ccd/...） | 构建脚本自动处理 |
| `third_party/ocs2/ocs2_python_interface`、`ocs2_robotic_assets`、`ocs2_slp` 等可选包 | Python 包装/机器人资产/备选求解器 | 按需使用，不需要通读 |

### 如何在实际开发中做到“不需要学 B/C 类库”？

1. **头文件边界纪律**：算法层（`src/legged_interface`、`src/legged_wbc`、`src/legged_estimation` 或你的新包）只 `#include`
   OCS2 公共头、Pinocchio 公共头、Eigen（经 `ocs2_core/Types.h`）；不在算法头文件里出现 `<boost/...>`、
   `<blasfeo...>`、`<hpipm...>`、`<qpOASES...>`、`<GLFW/...>`、`<mujoco/...>`。
   （例如 `legged_wbc` 只在 `WeightedWbc.cpp`/`HoQp.cpp` 内部用 qpOASES，对外只暴露 `vector_t update(...)`；
   想改 WBC 时用它的 `Task` 抽象，不要直接和 qpOASES 打交道。）
2. **CMake 目标隔离**：算法库只链接 `ocs2_*`/`pinocchio::pinocchio` 等公开目标；
   `qpOASES` 是 `legged_wbc` 的 PRIVATE 依赖；`blasfeo`/`hpipm` 由 `ocs2_sqp` 内部携带；
   `MuJoCo`/`GLFW` 只属于 `sim` 目标，算法库永远不 `link sim`。新建自己的算法库时照此办理。
3. **报错/调试分流**：
   * 调用栈在 `src/legged_*`、OCS2 的 cost/constraint/dynamics/initializer、或你自己的算法代码 → 这是你的算法域；
   * 调用栈在 Boost/urdfdom/assimp/GLFW/qpOASES/BLASFEO/HPIPM → 99% 是构建配置、参数或数值输入问题，按“基础设施”处理（查 API 用法、看输入矩阵维度/NaN、看 OCS2 设置），**不要打开这些库源码通读**；
   * 想验证某层：在算法接口处打印/断点（例如 `WbcBase::update` 输入输出、`updateStateEstimation` 的 `rbdState`、任务轨迹），比读底层库源码更快。
4. **文档/示例只从 A 类取**：学习算法只看 OCS2 的 tests/examples、Pinocchio 的 examples、legged_control 本身；B/C 类只用其公开 API 表。
5. **版本与构建交给脚本**：`scripts/build_thirdparty.sh` 与 `third_party/install` 固定所有依赖版本；升级依赖是基础设施工作，不是算法开发工作。

---

## 2. 主链路精读：`apps/run_sim.cpp` 到底做了什么

打开 `apps/run_sim.cpp`（约 350 行），它相当于原 `legged_control/legged_controllers/src/LeggedController.cpp` 的 ROS-free 重写。
按初始化顺序读：

| 步骤 | 代码对象 | 作用 |
|---|---|---|
| 1 | 参数解析 / 日志初始化 | `steps [gait] [vx] [vy] [wz] [gt] [view]`；所有 stdout/stderr 重定向到 `log/run_sim_*.log`，`cfg/cppad`、SQP 日志也都落在 `log/` |
| 2 | `LeggedInterface(taskFile, urdfFile, refFile)` | 从 `task.info/reference.info/a1.urdf` 加载模型设置、MPC/SQP/DDP/IPM 设置、Pinocchio 模型、质心模型信息（状态/输入维数、足端 frame、接触名、默认关节角） |
| 3 | `setupOptimalControlProblem(...)` | 构造 OCP：`LeggedRobotDynamicsAD`、跟踪代价、4 足摩擦锥(软约束)、零力/零速/法向速度等式约束、自碰撞软约束、`LeggedRobotPreComputation`，以及 `TimeTriggeredRollout` 和 `LeggedRobotInitializer` |
| 4 | `SqpMpc` + `setReferenceManager` + `GaitReceiver` | 创建 SQP 求解器；`setReferenceManager` 使用 `SwitchedModelReferenceManager`（替代 ROS 版）；`GaitReceiver` 作为 `SolverSynchronizedModule` 接收步态切换请求 |
| 5 | `TargetTrajectoriesCommand` | 加载 `comHeight/defaultJointState/targetVelocity/timeHorizon`，把 `cmd_vel`/goal 转成 OCS2 `TargetTrajectories` |
| 6 | `CentroidalModelRbdConversions` / `CentroidalModelPinocchioMapping` / `PinocchioEndEffectorKinematics` | 估计器/控制器与 OCS2 质心状态、足端运动学之间的转换工具 |
| 7 | `MPC_MRT_Interface` + `initRollout` | 实时线程从 MPC 求解器取最新策略（policy/modeSchedule），主线程用它做 `evaluatePolicy` |
| 8 | `StateEstimateBase`（`KalmanFilterEstimate` 或 `FromGroundTruthEstimate`） | 输入关节 q/dq、接触标志、IMU 四元数/机体系角速度/比力；输出 `rbdState`（36 维），再经 `computeCentroidalStateFromRbdModel` 转成 24 维 OCS2 state |
| 9 | `WeightedWbc` | 由 MPC 的 `optimizedState/Input` 与估计的 `measuredRbdState` 求 WBC QP，输出 `[qdd(18), f_c(12), tau(12)]`，取 `tau=x.tail(12)` |
| 10 | `SafetyChecker` | 检查 ZYX 俯仰/横滚是否超过 ±90°（姿态翻转保护） |
| 11 | `MujocoSim` | 加载 `a1.xml`，reset 到默认关节角+base 高度 0.3208；提供 `jointPositions/jointVelocities/imu()/contacts()/basePosition()/setJointTorques/step/timestep` |
| 12 | `MujocoViewer`（`view` 时） | 封装原生 `mujoco::Simulate`（passive 模式）；渲染线程 `RenderLoop`，主线程 60Hz `sync()`，步进时短暂 `lock()` |
| 13 | 启动：初始观测 → `TargetTrajectories` → 等 `initialPolicyReceived()` | 与原作者 `LeggedController::starting` 流程一致 |
| 14 | 主循环 500Hz（`dt=0.002`） | `updateStateEstimation` → 可选更新目标轨迹 → `setCurrentObservation` → 每 5 步请求 MPC 线程 `advanceMpc()`（仿真时间 100Hz）→ `updatePolicy/evaluatePolicy` → `wbc->update` → 安全层 → 施加 `tau=0*(posDes-pos)+3*(velDes-vel)+ff` → `sim.step()` → 60Hz `viewer->sync()` → 0.5s 打印状态 |
| 15 | 退出 | 停 MPC 线程并 join；OCS2 `SqpSolver` 析构时输出 SQP benchmark 与 `log/sqp/log_*.txt` |

### 2.1 必须记住的维度与坐标约定

| 数据 | 维度/顺序 | 说明 |
|---|---|---|
| Pinocchio generalized coord `q` | 18 = 平移(3) + `JointModelSphericalZYX`(3) + 关节(12) | 由 OCS2 `centroidal_model::createPinocchioInterface` 构造；`q[0:3]` pos，`q[3:6]` ZYX 欧拉（不是四元数！），`q[6:]` 关节 |
| Pinocchio velocity `v` | 18 = 线速度/角速度/关节速度 | 浮基角速度在 `SphericalZYX` 参数化下是世界系角速度 |
| `rbdState`（`StateEstimateBase`/KF/WBC 输入） | 36 = `[zyx(3), pos(3), joints(12), angVelWorld(3), linVelWorld(3), jointVel(12)]` | 注意与 pinocchio `q` 的排列不同：`rbdState` 里 **zyx 在 pos 前** |
| OCS2 质心 state `x` | 24 = 归一化质心动量(6: 线动量/质量、角动量/质量) + base pose(6: pos(3)+ZYX(3)) + 关节角(12) | 用 `centroidal_model::getBasePose/getJointAngles/...` 读写，不要手算偏移 |
| OCS2 input `u` | 24 = 接触力(4×3=12) + 关节速度(12) | 接触力顺序与 `contactNames3DoF` 一致：默认 `LF_FOOT, LH_FOOT, RF_FOOT, RH_FOOT` |
| 关节顺序（本工程） | `LF_HAA/HFE/KFE, LH_..., RF_..., RH_...` | 与 `reference.info` 的 `defaultJointState`、MuJoCo actuator、URDF 一致；换机器人时必须同步 |
| 足端接触 bool | 4 个，顺序 LF,LH,RF,RH | `MujocoSim::contacts()` 由碰撞法向力 >0.5N 得到；`1` 为触地（如 `1001` 表示 LF+RH 触地） |
| IMU | 四元数 w,x,y,z；gyro 机体系；accelerometer 为比力 | MuJoCo free joint qpos quaternion 为 wxyz；KF 使用 `R*a_local+g` 得到世界加速度 |
| WBC 决策变量 `z` | 42 = `qdd(18)` + 接触力`f_c(12)` + 关节力矩`tau(12)` | `WbcBase::formulate*Task` 的行块：`a z = b`（等式）、`d z ≤ f`（不等式） |
| KF 状态/量测 | `xHat`: 18 = base pos(3)+vel(3)+foot pos(4×3)；`y`: 28 = foot pos(12)+foot vel(12)+foot height(4) | `LinearKalmanFilter.cpp` 构造 `a_,b_,c_,q_,p_,r_`；接触腿 vs 摆动腿通过协方差放大权重 |

---

## 3. 按层学习：读哪些源码、做什么小实验

### 3.1 Pinocchio（最小必要子集）

不要通读 Pinocchio；掌握以下调用链即可（本工程 `legged_wbc`/`legged_estimation` 实际用到）：

```cpp
const auto& model = pinocchioInterface_.getModel();
auto& data = pinocchioInterface_.getData();
// 正运动学 + 足端 frame 位置/雅可比
pinocchio::forwardKinematics(model, data, q);
pinocchio::updateFramePlacements(model, data);
pinocchio::computeJointJacobians(model, data, q);
Eigen::Matrix<double,6,Eigen::Dynamic> jac(6, model.nv);
pinocchio::getFrameJacobian(model, data, frameId, pinocchio::LOCAL_WORLD_ALIGNED, jac);
// 刚体动力学：M(q), nle(q,v), aba/rnea/crba/centroidal 等
pinocchio::crba(model, data, q); data.M.triangularView<Eigen::StrictlyLower>() = data.M.transpose().triangularView<Eigen::StrictlyLower>();
pinocchio::rnea(model, data, q, v, a);   // tau = M a + nle
pinocchio::computeCentroidalMomentum(model, data); // 见 pinocchio/algorithm/centroidal.hpp
```

练习/对照资料：
* `third_party/src/pinocchio/examples/overview-urdf.py`（URDF→model 的基本 API）、`collisions.py`（geometry/collision 查询概念）、`casadi/casadi-rnea.cpp`/`casadi-aba.cpp`（`rnea/aba` 的物理含义；CasADi 支持在构建中被关闭，但公式概念一致）
* `third_party/src/pinocchio/doc/pinocchio_cheat_sheet.tex`（API 速查）、`doc/_porting/*`（版本差异，遇到 API 问题再查）
* 小实验：加载 `config/assets/a1.urdf`，打印 4 个足球的初始位置，与 MuJoCo `data.xpos`（或 `MujocoSim` 读取的足端位置）核对；验证默认关节角下足底高度 ≈0.3008m（+球半径0.02 ≈ 0.3208m 初始 base 高度）。

### 3.2 OCS2：先理解“一个 OCP 的组成”，再看求解器

关键文件（全部在 `third_party/ocs2/`）：
* `ocs2_oc/include/ocs2_oc/oc_problem/OptimalControlProblem.h`：OCP 就是一堆可插拔集合：
  `dynamicsPtr`（系统流映射 `dot x = f(t,x,u)`）、`costPtr`/`stateCostPtr`/`finalCostPtr`、
  `equalityConstraintPtr`/`inequalityConstraintPtr`/`state*ConstraintPtr`、
  `softConstraintPtr`/`stateSoftConstraintPtr`（软约束）、`preComputationPtr`、`referenceManagerPtr` 等。
* `ocs2_core/include/ocs2_core/constraint/StateInputConstraint.h`、`cost/StateInputCost.h`、
  `dynamics/SystemDynamicsBase.h`（及 `SystemDynamicsBaseAD.h` CppAD 版本）：你写新代价/约束/动力学时继承这些接口。
* `ocs2_core/include/ocs2_core/reference/TargetTrajectories.h`、`ModeSchedule.h`：
  `TargetTrajectories{timeTrajectory, stateTrajectory, inputTrajectory}`；`ModeSchedule{modeSequence, eventTimes}`。
* `ocs2_oc/include/ocs2_oc/synchronized_module/ReferenceManagerInterface.h` 与 `ReferenceManager.h`：
  `preSolverRun(initTime, finalTime, initState)` 里 `modifyReferences` 把目标轨迹与模式序列结合；`BufferedValue` 做线程安全缓冲。
* `ocs2_oc/include/ocs2_oc/oc_solver/SolverBase.h`、`ocs2_mpc/include/ocs2_mpc/MPC_MRT_Interface.h`：
  求解器 -> 策略 -> 实时控制线程；`SqpMpc` 是对 `SqpSolver` 的封装（`ocs2_sqp/ocs2_sqp/include/ocs2_sqp/SqpMpc.h`）。

读官方足式示例（`third_party/ocs2/ocs2_legged_robot/`，与 `src/legged_interface` 对照看差异）：
* `src/LeggedRobotInterface.cpp`：最简 OCP 组装（dynamics、base tracking cost、摩擦锥/零力/零速/法向速度约束、自碰撞、initializer、rollout）
* `src/dynamics/LeggedRobotDynamicsAD.cpp`：把质心动力学写成 AD 流映射（`computeFlowMap`）
* `src/constraint/FrictionConeConstraint.cpp`、`ZeroForceConstraint.cpp`、`ZeroVelocityConstraintCppAd.cpp`、`NormalVelocityConstraintCppAd.cpp`
* `src/foot_planner/SwingTrajectoryPlanner.cpp`、`gait/GaitSchedule.cpp`、`gait/ModeSequenceTemplate.cpp`
* 测试示例：`third_party/ocs2/ocs2_legged_robot/test/`（ANYmal factory、约束测试）、
  `third_party/ocs2/ocs2_centroidal_model/test/testAnymalCentroidalModel.cpp`、
  `third_party/ocs2/ocs2_pinocchio_interface/test/testPinocchioInterface.cpp`、
  `third_party/ocs2/ocs2_core/test/{cost,constraint,dynamics,initialization,integration,reference}/`、
  `third_party/ocs2/ocs2_oc/test/{rollout/testTimeTriggeredRollout.cpp,oc_problem/testOcpToKkt.cpp,...}`、
  `third_party/ocs2/ocs2_sqp/test/testUnconstrained.cpp`/`testSwitchedProblem.cpp`、
  `third_party/ocs2/ocs2_slp/test/`、`third_party/ocs2/ocs2_ddp/test/`。
  （这些测试在构建时被关闭；阅读即可，或照着 `apps/test_hoqp.cpp` 风格写你自己的小型可执行测试。）

最小 OCP → 求解 → 实时接口的理解顺序：
`OptimalControlProblem` 组装 → `TimeTriggeredRollout`/`Initializer` 提供给求解器做初始化/线搜索 →
`SqpMpc`（或 `SqpSolver`/`SlpSolver`/`Ddp`）在后台按频率求解 →
`MPC_MRT_Interface` 维护最新 `PrimalSolution`/modeSchedule → 控制循环用
`evaluatePolicy(time, state, optimizedState, optimizedInput, plannedMode)` 得到当前时刻状态/输入 →
WBC 或直接控制。

### 3.3 NMPC 在 `src/legged_interface` 中的具体实现

打开 `src/legged_interface/src/LeggedInterface.cpp`：
* `setupModel`: `centroidal_model::createPinocchioInterface(urdfFile, jointNames)`（构建带浮基+足端 frame 的模型）；
  `createCentroidalModelInfo(...)`（state/input 维数、接触 frame 索引、默认关节角等）。
* `setupOptimalControlProblem`:
  * 动力学：`LeggedRobotDynamicsAD(*pinocchioInterfacePtr_, centroidalModelInfo_, "dynamics", modelSettings_)`
    （见 `third_party/ocs2/ocs2_legged_robot/src/dynamics/LeggedRobotDynamicsAD.cpp`）
  * 代价：`getBaseTrackingCost(taskFile, info, verbose)` → 读取 `Q/R` 权重，构造 `LeggedRobotQuadraticTrackingCost`
    （`src/legged_interface/include/legged_interface/cost/LeggedRobotQuadraticTrackingCost.h`）
  * 约束（对每个足 `LF_FOOT..`）：
    - `FrictionConeConstraint` 或 `FrictionConeSoftConstraint`（`frictionConeTask.frictionCoefficient`）
    - `ZeroForceConstraint`（摆动腿接触力=0）
    - `ZeroVelocityConstraintCppAd`（支撑腿足端速度=0）
    - `NormalVelocityConstraintCppAd`（摆动腿法向速度跟踪步态规划）
  * 自碰撞：`getSelfCollisionConstraint` 使用 `PinocchioGeometryInterface`（coal）根据 `task.info` 的 `selfCollision.collisionLinkPairs`（8 对）计算距离，软约束
  * `setupPreComputation`: `LeggedRobotPreComputation` 在求解器每次调用前根据 modeSchedule/target 预计算足端参考轨迹等
  * `setupReferenceManager`/`loadGaitSchedule`: `SwitchedModelReferenceManager(gaitSchedule, swingTrajectoryPlanner)`；
    `gait.info` 定义 gait 模板；`reference.info` 定义 `initialModeSchedule` 和 `defaultModeSequenceTemplate`
  * `initializerPtr_`: `LeggedRobotInitializer`
* 相关约束/规划文件：
  `src/legged_interface/src/constraint/SwingTrajectoryPlanner.cpp`（摆动腿 CubicSpline/SplineCpg 轨迹）、
  `src/legged_interface/src/SwitchedModelReferenceManager.cpp`、`LeggedRobotPreComputation.cpp`。

### 3.4 WBC：从任务到 QP

`src/legged_wbc/`（约 600 行，纯 Pinocchio + qpOASES）：
* `Task.h`: `Task{matrix_t a_, d_; vector_t b_, f_}` 表示 `a z = b`（等式）+ `d z ≤ f`（不等式）；
  多个任务可 `+` 拼接、`*` 权重缩放。
* `WbcBase.cpp`:
  * `update(...)`：`updateMeasured(rbdState)`（`forwardKinematics`、`computeJointJacobians`、`updateCentroidalDynamics`，缓存 `M, nle, J, Jdot`）→ `updateDesired(stateDesired,inputDesired)` → 子类构造任务并解 QP。
  * `numDecisionVars_ = generalizedCoordinatesNum(18) + 3*numContacts(12) + actuatedDofNum(12) = 42`。
  * 任务构造：
    - `formulateFloatingBaseEomTask`：`M qdd + nle - J^T f_c = S^T tau`（等式约束中最高优先级）
    - `formulateTorqueLimitsTask`：`|tau| ≤ torqueLimitsTask`
    - `formulateFrictionConeTask`：支撑腿摩擦锥（5 面棱锥近似）；摆动腿接触力=0
    - `formulateNoContactMotionTask`：支撑腿 `J qdd + Jdot v = 0`（不滑动、不抬脚）
    - `formulateBaseAccelTask`：由质心状态/输入期望加速度跟踪
    - `formulateSwingLegTask`：摆动腿 PD 跟踪（`swingLegTask.kp/kd`）
    - `formulateContactForceTask`：接触力跟踪 MPC 期望 `f_c`
* `WeightedWbc.cpp`：把等式/不等式约束放入 `qpOASES::QProblem`，目标 = 加权跟踪任务
  `weight.swingLeg/baseAccel/contactForce`；解 `[qdd, f_c, tau]` 取 `tau`。
* `HierarchicalWbc.cpp`：用 `HoQp` 严格分层：task0(动力学 EOM + 力矩限制 + 摩擦锥 + 无接触运动) >
  task1(基座加速度 + 摆动腿) > task2(接触力跟踪)；`HoQp.cpp` 在零空间逐层求解（`apps/test_hoqp.cpp` 是单元测试样例）。
* 新 WBC 开发：继承 `WbcBase` 重写 `update()` 即可（参考两个现有实现），用 `Task`/`HoQp` 搭你的任务；
  不需要碰 qpOASES 源码。或在 `WeightedWbc::loadTasksSetting` 增加权重项，从 `task.info` 读取。

### 3.5 状态估计与观测预处理

`src/legged_estimation/`：
* `StateEstimateBase`：保存 `rbdState_`（36 维）、contact flags、IMU 数据；提供 `updateJointStates/updateContact/updateImu` 以及 `updateAngular/updateLinear`。
* `LinearKalmanFilter.cpp`：线性 KF：
  * 状态 `xHat` 18 = base 位置(3), base 速度(3), 4 足位置(12)；
  * 预测：`x_{k+1} = A x_k + B a`，`A` 中位置对速度积分、`B` 通过 IMU 比力投影得到世界加速度（`R*accel_local+g`），
    `Q` 为过程噪声（IMU 位置/速度噪声 ×系数，足位置噪声随接触状态缩放：摆动腿 ×100）；
  * 观测 `y` 28 = `-足端位置(12)`（pinocchio 正运动学算出）+ `-足端速度(12)` + `足高(4)`（接触腿更新 footHeight），`C` 对应
    `p_foot = p_base - leg_kinematics` 等关系；`R` 随接触状态缩放（摆动腿观测量不可信 ×100）；
  * 卡尔曼更新 `P = (I-KC)P`、`xHat += K(y-CxHat)`（`lu().solve`）；输出 `updateLinear(xHat_pos,xHat_vel)` 写回 `rbdState_`。
  * 调节入口：`task.info` 的 `kalmanFilter.*`（`footRadius` 要与 MJCF 球半径一致；过程/量测噪声）。
* `FromGroundTruthEstimate`：仿真真值直接构造 `rbdState`（`quatToZyx`、世界系角速度、世界系速度），`run_sim ... gt` 启用；调试控制器时优先用它隔离估计误差。
* 观测预处理约定：`run_sim.cpp` 的 `updateStateEstimation` 是“传感器→算法输入”的适配层：
  读 `sim.jointPositions/jointVelocities/imu()/contacts()` → 填 `StateEstimateBase::update*` → 调 `update` →
  `CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel` → 处理 yaw 连续化（`shortestAngularDistance`）→ `mode = stateEstimate->getMode()`。
  你的新算法如果要接真实传感器，只需要替换这一层的数据来源（MuJoCo/真机 → `Observation` 结构体）。

---

## 4. 开始新算法开发：推荐工程结构与实践流程

### 4.1 不要继续往 `run_sim.cpp` 堆代码：抽出 Controller 接口

建议以后新增算法都按以下方式组织（继续保留 `src/sim` 为通用组件）：

```
src/
  sim/                     # 通用平台层（已存在，复用）：
    MujocoSim.h            # 读状态/接触/IMU，写力矩/step
    MujocoViewer.h         # 原生 simulate UI（可选）
  my_controller/           # 你的算法库（不依赖 Mujoco/GLFW）
    include/my_controller/
      Observation.h        # 传感器预处理后的输入
      ControlCommand.h     # 控制器输出
      LocomotionController.h  # 抽象接口
    src/...
apps/
  run_my_controller.cpp    # 薄壳：初始化 sim + controller + 循环 + 日志
```

**边界接口建议（示例签名）**：

```cpp
struct Observation {
  double time = 0.0;
  Eigen::VectorXd jointPos, jointVel;        // 12
  Eigen::Quaterniond quat;                   // 基座姿态（由 IMU 姿态或估计得到）
  Eigen::Vector3d gyroBody, accelBody;       // IMU 机体系角速度/比力
  std::array<bool, 4> contacts{};            // LF,LH,RF,RH
};

struct ControlCommand {
  Eigen::VectorXd tau;                       // 12，力矩前馈
  Eigen::VectorXd posDes, velDes;            // 可选：与 tau 一起送 hybrid 接口
  double kp = 0.0, kd = 0.0;                 // 本工程默认 0 / 3（与原版一致）
};

class LocomotionController {
 public:
  virtual ~LocomotionController() = default;
  virtual void reset(const Observation& obs) = 0;
  virtual ControlCommand update(const Observation& obs, double dt) = 0;
};
```

在应用薄壳里，算法开发者只需要关心：
`obs = preprocess(sim);` → `cmd = controller->update(obs, dt);` → 把 `cmd` 写给 `MujocoSim`（力矩或复刻 hybrid
`kp*(posDes-q)+kd*(velDes-dq)+ff`）；MuJoCo/GUI/模型/接触/IMU/日志都是平台层复用。已有的 `run_sim.cpp` 就是这种
结构的一个“内联实现”（只是把 controller 逻辑写成了 main 里的 lambda），你可以逐步把其中 MPC/WBC/KF 的组装移到一个
`LeggedController` 类里，或在新的 app 中直接照抄骨架并只替换中间部分。

### 4.2 三种常见开发路径

#### 路径 1：在现有 OCS2 栈上改（最常见，推荐先做）

| 想做的事 | 改哪里 | 注意事项 |
|---|---|---|
| 改跟踪权重/步态高度/速度 | `config/a1/{task,reference,gait}.info` | `Q/R`、`comHeight`、`swing_trajectory_config`、`gait.info`；先用 `gt` + `trot` 验证 |
| 加/改代价项 | `src/legged_interface/src/LeggedInterface.cpp::setupOptimalControlProblem` + 新类继承 `StateInputCost`/`StateCost`（参考 `LeggedRobotQuadraticTrackingCost.h`） | `task.info` 加参数；`loadData` 读取；注意 CppAD 缓存在 `log/cppad/a1`（自动按缺失重建，删掉可强编） |
| 加/改约束 | 同上，参考 `FrictionConeConstraint`/`ZeroVelocityConstraintCppAd`/`NormalVelocityConstraintCppAd`/`ZeroForceConstraint` | 硬约束用 `equalityConstraintPtr`/`inequalityConstraintPtr`，软约束用 `softConstraintPtr` + penalty（参考 `getFrictionConeSoftConstraint`） |
| 改动力学模型（SRBD vs full centroidal） | `task.info` `centroidalModelType`；`LeggedRobotDynamicsAD` + `CentroidalModelInfo` | 改模型后检查状态/输入维度变化与 WBC/Estimation 是否匹配 |
| 改步态/摆动腿轨迹 | `gait.info`（模板）、`swing_trajectory_config`、`SwingTrajectoryPlanner.cpp`、`GaitReceiver` | 步态切换由 `gaitReceiver->setGait()` 触发，在 MPC horizon 末尾生效 |
| 切换求解器 | 在 `run_sim.cpp` 里换 `SqpMpc` 包装；`ocs2_slp` 已编译；DDP/IPM 也在库中 | 先阅读 `ocs2_sqp/SqpSettings` 的选项含义 |

#### 路径 2：替换 WBC 或状态估计器

* **WBC**：新建 `class MyWbc : public WbcBase`（或独立类）实现 `update(stateDesired,inputDesired,rbdState,mode,period)`：
  - 复用 `WbcBase::updateMeasured/updateDesired` 得到 `M/nle/J/Jdot`、任务矩阵；
  - 用 `Task` + `HoQp`（层级）或 `qpOASES::QProblem`（加权，参考 `WeightedWbc`）解你的 QP；
  - 在 `run_sim`（或你的 app）里替换 `std::make_shared<WeightedWbc>`；
  - 用 `./build/apps/test_hoqp` 和 `gt` 模式验证；注意决策变量 42 维与 `Task` 行块拼接。
* **状态估计**：新建继承 `StateEstimateBase` 的类实现 `update(scalar_t time, scalar_t period)`：
  - 复用 `updateJointStates/updateContact/updateImu` 与 `PinocchioEndEffectorKinematics`；
  - 用 `task.info` 的 `kalmanFilter.*` 或自定义 `loadSettings()`；
  - 对照 `FromGroundTruthEstimate`/`gt` 模式评估误差（位置/速度/姿态），重点看接触状态切换时是否抖动。

#### 路径 3：完全自定义控制器（CPG / RL / 自写 MPC / TSID）

不依赖 OCS2 的 `LeggedInterface/SqpMpc` 也能使用平台层：
1. 新建 `src/my_controller`，只用 Eigen + Pinocchio（可选）+ 你的控制律；
2. 新建 `apps/run_my_controller.cpp`：核心骨架：

```cpp
MujocoSim sim(mjcfFile, jointNames, 0.3208);
sim.reset(defaultJointAngles);
std::optional<MujocoViewer> viewer; // view 时创建
MyController ctrl; // 你的算法（加载自己的参数）
Obs preprocess(const MujocoSim& sim); // 读关节/IMU/接触 + 你的滤波/估计
auto obs = preprocess(sim); ctrl.reset(obs);
for (int step=0; /*...*/; ++step) {
  obs = preprocess(sim);                       // 传感器数据预处理（算法输入）
  ControlCommand cmd = ctrl.update(obs, dt);   // 纯算法输出
  if (viewer) { auto lk = viewer->lock(); sim.setJointTorques(cmd.tau); sim.step(); }
  else        { sim.setJointTorques(cmd.tau); sim.step(); }
  if (viewer) { /* ~60Hz viewer->sync(); if shouldClose break; */ }
  /* 日志/安全/配置 */
}
```
3. 模型/环境/imu/接触/可视化零改动复用；需要训练/评估时把 `preprocess` 替换成你的传感器接口即可迁移到真机或 ROS2。

### 4.3 新机器人/新参数的复用清单

* 机器人本体/惯量/关节限位/摩擦/环境：`config/assets/<robot>.{urdf,xml}`（由 `tools/urdf2mjcf.py` 生成）；**不要改 `MujocoSim` 逻辑**。
* 关节顺序、足端名称、默认关节角、base 初始高度、IMU 安装：与 `config/*/task.info`、`reference.info`、URDF/MJCF 保持一致；
  `run_sim` 中 `jointNames` 与 `MujocoSim` 中足端 geom 前缀（`LF_FOOT_collision*`）需匹配。
* 参数全部放进 `config/*/`（或你自己的配置文件），不要把常数硬编码进控制循环；
* `run_sim` 目前对 A1 路径硬编码，换机器人/新 app 时把路径/机器人名做成参数（或复制 app 改配置）。

---

## 5. 调试、日志与性能工作流

* 所有输出已集中到 `<project>/log/`：
  * `log/run_sim_<时间戳>.log`：完整 stdout/stderr（`log/latest.log` 为最新符号链接）；
    终端只打印一行日志路径。
  * `log/sqp/log_<时间戳>.txt`：OCS2 SQP 每次迭代明细（`SqpSettings::enableLogging`，默认路径已被代码改为 `log/sqp/`）。
  * `log/cppad/a1/`：OCS2 CppAD 自动生成的代码与 `.so` 缓存（首次运行编译约几十秒，之后复用；改了 URDF/OCP 后删掉该目录或设 `recompileLibrariesCppAd true` 强制重建）。
* 调试顺序：
  1. **headless + `gt`**：`./build/apps/run_sim 1000 trot 0.3 0 0 gt` 排除估计误差，先验证控制器/模型；
  2. **headless + KF**：验证估计器与接触/IMU 约定；
  3. **加 `view`**：`./build/apps/run_sim 1500 trot 0.3 0 0 view`（先 `source scripts/env.sh`）；原生 MuJoCo 菜单/面板可看姿态、接触、控制曲线/模型；
  4. 看 `log/latest.log` 的 `[run_sim]` 状态行与退出 benchmark：SQP 单次平均耗时 / 各阶段占比、是否接近 10ms 周期（100Hz）、是否有 Safety/`ERROR`/`WARN`；
  5. 对比实验固定随机种子/参数，至少跑 5~10s，比较接触序列、base 高度/姿态、tracking 误差、最大力矩。
* 常见性能/配置提示：
  * `Failed to set thread priority (SCHED_FIFO): insufficient permissions`：普通用户无实时调度权限时的**无害警告**；OCS2 自动回落默认优先级。
    想消除可把 `task.info` 中的 `threadPriority` 设为 0（放弃 SCHED_FIFO）。
  * 日志中的 `SQP Benchmarking` 只在程序退出时由 `SqpSolver` 析构打印；501 次迭代 ≈ 5s×100Hz + 初始策略，正常。
  * 修改 `task.info` 后若只在运行中不生效，检查是否重新加载（程序启动时读取）。
  * 不要在 500Hz 循环里 `std::cout`；日志走文件（已重定向）。

---

## 6. 分阶段练习路线（建议按顺序完成）

| 阶段 | 目标 | 做法/验收 |
|---|---|---|
| 0 环境与阅读 | 能解释 `run_sim.cpp` 全流程 | `source scripts/env.sh` 跑通站立/trot/view；对照 §2 表格说出每一步输入输出 |
| 1 模型运动学 | 会用 Pinocchio 做正运动学/雅可比 | 写小 `apps/` 程序加载 `a1.urdf`，输出足端位置/雅可比；与 MuJoCo `xpos` 或实际接触高度核对 |
| 2 参数化调参 | 熟悉 NMPC/WBC 参数影响 | 改 `comHeight`/`Q/R`/`swingHeight`/`gait.info`（pace/bound）；观察日志/窗口中的高度/步态/稳定性 |
| 3 估计器 | 理解 KF 与 GT 差异 | 用自己的简单滤波（如互补滤波）替换 KF；跑 `gt` 对照，记录姿态/位置误差 |
| 4 WBC | 会写任务、分层求解 | 切换 `HierarchicalWbc` 对比；在 `WeightedWbc` 增加一个任务（如关节角加速度惩罚/足端高度惩罚），用 `test_hoqp` + `gt` 验证 |
| 5 OCP 扩展 | 会加代价/约束 | 在 `LeggedInterface::setupOptimalControlProblem` 加新代价（如速度跟踪/关节速度惩罚）或软约束；删 `log/cppad/a1` 重编验证 |
| 6 新控制器 | 独立实现算法模块 | 按 §4.1 建 `src/my_controller` + `apps/run_my_controller.cpp`，替换 WBC 或完全自写控制律（CPG/简单 PD/自定义 QP/RL 策略），复用 `MujocoSim/MujocoViewer` 与原模型参数，完成一次站立→行走实验 |
| 7 扩展 | 感知/仿真/真机接口 | 加地形/外力/传感器噪声到 MJCF；用 `scripts/env.sh` 保持环境隔离；需要时再把算法库包成 ros2_control 控制器（算法层无需改） |

---

## 7. 关键约定与常见坑

1. **四元数顺序**：MuJoCo free joint `qpos[3:7]` 与 Eigen `Quaterniond` 都是 `(w,x,y,z)`；原 ROS IMU 消息是 `(x,y,z,w)`，跨传感器接入要转换。
2. **姿态表示**：OCS2/legged_control 的状态/足端运动学用 ZYX 欧拉角（`quatToZyx`/`RotationTransforms`）；Pinocchio 根关节是 `Translation + SphericalZYX`，不是四元数。
3. **`rbdState` 与 Pinocchio `q` 布局不同**：`rbdState = [zyx, pos, joints, angVel, linVel, jointVel]`；KF 内部构造 `qPino=[pos, zyx, joints]` 时注意映射（见 `LinearKalmanFilter.cpp`）。
4. **接触顺序**与足端名字：`LF,LH,RF,RH`；`ModeSchedule` 的 mode 名为 `LF_RH`/`RF_LH` 等（`gait.info`/`MotionPhaseDefinition.h`）。新机器人改名字要同步 `task.info`/`ModelSettings`/`MujocoSim`。
5. **力矩指令语义**：本工程复刻原版 `kp=0,kd=3,ff=torque`；改 hybrid 接口时保持与真机/仿真一致（原 `LeggedHWSim::writeSim` 公式）。
6. **CppAD 缓存**：当前缓存目录是 `log/cppad/a1`（代码里覆盖了 `task.info` 默认 `/tmp` 路径）；修改动力学/约束/URDF 后删掉该目录或设 `recompileLibrariesCppAD true`。
7. **WSL2 可视化**：用 `source scripts/env.sh`（自动 `LIBGL_ALWAYS_SOFTWARE=1` + 显示变量），否则 WSLg 默认 GL 驱动可能慢/退出崩溃；原生窗口内 Run/Pause 不控制我们的物理循环（`Simulate` passive 模式）。
8. **日志**：统一见 `log/latest.log`；不要往 `/tmp` 找输出。

---

## 8. 本地示例/文档索引速查

| 主题 | 本地路径 |
|---|---|
| OCS2 核心接口/测试示例 | `third_party/ocs2/ocs2_core/test/`、`ocs2_oc/include/ocs2_oc/oc_problem/OptimalControlProblem.h`、`ocs2_oc/test/` |
| OCS2 足式模型/约束/规划范本 | `third_party/ocs2/ocs2_legged_robot/src/`、`third_party/ocs2/ocs2_legged_robot/test/` |
| OCS2 SQP/SLP/DDP/IPM | `third_party/ocs2/ocs2_sqp/test/`、`ocs2_slp/test/`、`ocs2_ddp/test/`、`ocs2_ipm/test/`、`ocs2_mpc/src/MPC_MRT_Interface.cpp` |
| Pinocchio 运动学/动力学示例 | `third_party/src/pinocchio/examples/`、`third_party/src/pinocchio/doc/`（`pinocchio_cheat_sheet.tex`） |
| MuJoCo 基础 API 示例 | `third_party/src/mujoco/sample/{basic.cc,render.cc}`（了解即可，实际用 `src/sim` 封装） |
| legged_control 原始参考 | 兄弟目录 `../legged_control/`（`legged_controllers/src/LeggedController.cpp` 等） |
| OCS2 官方文档（在线） | <https://leggedrobotics.github.io/ocs2/>（Robotic Examples → Legged Robot） |
| 求解器/优化基础专题与 demos | `docs/SOLVER_FOUNDATIONS.md`、`examples/solvers/demo_*.cpp` |
| 标准化开发参考（run_sim 逐段讲解 + 开发 SOP + 示例） | `docs/STANDARD_DEV_GUIDE.md`、`apps/run_sim.cpp`、`apps/run_pd_stand.cpp`、`src/example_controller/` |
| 本项目迁移/构建/用法 | `docs/MIGRATION.md`、`docs/USAGE_DEVELOPMENT.md`、`README.md` |
