# legged_mujoco 迁移文档

本文档记录把 `legged_control` + `OCS2` + `pinocchio` + `hpp-fcl/coal` 从 ROS1/ROS2 + Gazebo
体系迁移为**纯 C++/CMake + MuJoCo、所有第三方源码工作区内编译**的完整过程，包括：
原始资产去向、OCS2 取舍与去 ROS 化、源码级补丁、第三方库构建、验证结果与已知限制。

---

## 1. 目标与约束

| 目标 | 落实方式 |
|---|---|
| 保留全部算法 | OCS2 NMPC(OCP 建模 + SQP)、WBC(Weighted/Hierarchical QP)、KF 状态估计、自碰撞约束、目标轨迹与步态调度、安全层 |
| 去掉 ROS1/ROS2 中间层 | 不用 catkin/ament/colcon/ros_control/tf2/pluginlib；OCS2 里纯算法包通过 CMake shim 编译 |
| 去掉 Gazebo 仿真 | MuJoCo 4.2.0（源码编译），模型由原 A1 xacro/URDF 转换 |
| 不依赖本机预装库 | Eigen、Boost、urdfdom、coal、assimp、pinocchio、qpOASES、BLASFEO、HPIPM、MuJoCo 全部在 `third_party/` 内源码编译，安装到 `third_party/install` |
| 可以在全新机器重建 | `third_party/src` 已包含所有第三方源码；无网络/无 ROS/无 `/opt/openrobots` 也可重建 |

**验证标准**：`env -i PATH=/usr/bin:/bin ./build/apps/run_sim ...` 可运行；`ldd` 仅剩编译器运行时（libstdc++/libc/libm/libgcc/libgomp）。

---

## 2. 架构对比

迁移前：

```
roslaunch / ros_control (controller_manager)
   └─ LeggedController (ros_control MultiInterfaceController plugin, 500Hz)
        ├─ 读 ros_control HybridJointInterface / ImuSensorInterface / ContactSensorInterface
        ├─ OCS2 LeggedInterface + SqpMpc + MPC_MRT_Interface (独立 MPC 线程 100Hz)
        ├─ KalmanFilterEstimate (发布 odom/pose topic)
        ├─ WeightedWbc (qpOASES QP)
        └─ 写 HybridJointHandle (posDes/velDes/kp/kd/ff)
Gazebo Classic: gazebo_ros_control + LeggedHWSim (传感器/接触/力矩)
```

迁移后（`legged_mujoco`）：

```
apps/run_sim.cpp (500Hz 主循环 + 100Hz MPC 线程)
   ├─ sim/MujocoSim ←→ MuJoCo 4.2.0 (A1 MJCF in config/assets/a1.xml)
   │    状态: 12 关节 q/dq, base pose/vel, IMU(quat/gyro/acc), 4 足接触
   ├─ LeggedInterface (src/legged_interface) → SqpMpc → MPC_MRT_Interface
   │    目标轨迹: TargetTrajectoriesCommand (cmd_vel 数学移植)
   │    步态切换: GaitReceiver (ROS-free SolverSynchronizedModule)
   ├─ 状态估计: KalmanFilterEstimate 或 FromGroundTruthEstimate ("gt")
   ├─ 转向倍率/安全: SafetyChecker
   └─ WeightedWbc → tau 命令 → MujocoSim::setJointTorques + mj_step()
```

所有模块在**同一个进程**中通过 C++ 接口直接调用，不再有 ROS topic/service。

---

## 3. `legged_control` 资产处置清单（完整性核对）

| 原包 / 文件 | 处置 | 新位置 | 说明 |
|---|---|---|---|
| `legged_interface` (10 cpp + 全部头文件) | ✅ 完整迁移 | `src/legged_interface/` | 纯 OCS2 OCP 构建；只改了补丁见 §5 |
| `legged_wbc` (`HoQp/WbcBase/WeightedWbc/HierarchicalWbc`) | ✅ 完整迁移 | `src/legged_wbc/` | 纯 Pinocchio + qpOASES |
| `legged_wbc/test/HoQp_test.cpp` | ✅ 去 gtest 移植 | `apps/test_hoqp.cpp` | 断言等价，`PASS` |
| `legged_estimation/StateEstimateBase` | ✅ 迁移并去 ROS | `src/legged_estimation/...` | 去掉 `ros::NodeHandle`、realtime_publisher、odom/pose 发布 |
| `legged_estimation/LinearKalmanFilter` | ✅ 迁移并去 ROS | 同上 | 去掉 tf2、topic 回调、odom 消息；保留完整 KF 方程；增加 `updatePositionEstimate()` 可选外部位置融合 |
| `legged_estimation/FromTopicEstimate` (cheater) | ✅ 等价替换 | `src/legged_estimation/FromGroundTruthEstimate.*` | 改为注入仿真真值（base pose/vel + gyro/acc） |
| `legged_controllers/SafetyChecker.h` | ✅ 完整迁移 | `src/legged_controller/include/...` | 原样 |
| `legged_controllers/TargetTrajectoriesPublisher` 的数学 | ✅ 迁移 | `src/legged_controller/TargetTrajectoriesCommand.*` | 去掉 ROS 订阅/TF，保留 `cmdVel/goal → TargetTrajectories` 公式与参数加载 |
| `legged_controllers/LeggedController.cpp` 主循环 | ✅ 迁移为独立程序 | `apps/run_sim.cpp` | 500Hz 循环、MPC 线程、启动等待初始策略、安全停机、`tau = 0*(posDes-pos)+3*(velDes-vel)+ff` 全部保留 |
| `ocs2_legged_robot_ros/gait/GaitReceiver` | ✅ 去 ROS 移植 | `src/legged_controller/GaitReceiver.*` | 改为线程安全 `SolverSynchronizedModule`，从 `gait.info` 加载步态并在 `preSolverRun` 插入 GaitSchedule |
| `legged_common/HybridJointInterface` | ✅ 语义替代 | `sim/MujocoSim` + `run_sim.cpp` | `HybridJointHandle` 是 ROS1 ros_control 类型；新的 12 通道力矩接口等价实现 pos/vel/kp/kd/ff 语义 |
| `legged_common/ContactSensorInterface` | ✅ 语义替代 | `MujocoSim::contacts()` | 用 MuJoCo 接触力（法向 >0.5N）生成 4 足接触 bool |
| `legged_common/generate_urdf.sh` | ✅ 替代 | `tools/urdf2mjcf.py` + xacro | 生成 URDF 后转为 MJCF（见 §8） |
| `legged_gazebo/LeggedHWSim` | ⏹ 由 MuJoCo 替代 | `src/sim/MujocoSim.*` | 传感器/力矩约定按原 `LeggedHWSim` 对齐（见 §8） |
| `legged_hw`, `legged_examples/legged_unitree_hw` | ⏹ 按需求排除（真机可选） | — | `legged_hw` 是 ROS1 `ros_control::RobotHW`（`JointStateInterface`/`ImuSensorInterface`/`HybridJointInterface`/`ContactSensorInterface`）与 `LeggedHWLoop`（`controller_manager` 线程）；`UnitreeHW` 封装 Unitree SDK 的 UDP `LowState/LowCmd` 协议、电机映射、电源/位置安全限制，并依赖仓库内预编译的 `libunitree_legged_sdk_amd64_*.so/.a` 与 LCM。它们不是算法，且需要真实 A1/Go1 才能测试，因此不在 MuJoCo 仿真迁移范围内。迁移路线见 §11 第 4 条 |
| `legged_controllers/visualization/*`、RViz | ⏹ 按需求排除 | — | 纯 ROS/RViz 可视化；可后续接 MuJoCo viewer 或日志 |
| `legged_controllers/launch`, `controllers.yaml`, `joy.yaml` | ⏹ 排除 | — | ROS launch / 手柄配置 |
| `legged_controllers/config/{a1,go1}/{task,reference,gait}.info` | ✅ 复制 | `config/{a1,go1}/` | 算法参数完整保留（默认使用 a1） |
| `legged_examples/.../legged_unitree_description` | ✅ 部分使用 | 生成 `config/assets/a1.urdf` | xacro 生成 A1 URDF 用于 pinocchio/OCS2 与 MuJoCo 模型 |
| `qpoases_catkin` (FetchContent 包装) | ✅ 替代 | `third_party/src/qpOASES` + `third_party/install` | 固定同一 commit，源码编译 |

**结论**：`legged_control` 中所有算法/控制相关代码均已迁移（interface、WBC、KF/GT 估计、安全层、目标轨迹、步态调度）；被排除的只有 ROS 中间层、Gazebo、ros_control 硬件接口、RViz/launch 等非算法部分。

---

## 4. OCS2 迁移与取舍

### 4.1 采用的源码基线与去 ROS 化方法

官方 OCS2 `main` 分支使用 catkin/ROS1，官方 `ros2` 分支目标是 Ubuntu 24.04 + Jazzy；本机是
Ubuntu 22.04 + Humble 且本项目要求无 ROS。因此采用社区已经完成 modern-CMake 重构的
`legubiao/ocs2_ros2`（`ros2` 分支，commit `299ba517`）作为基线，只抽取 ROS 无关的算法包。

去 ament/ROS 的机制（不修改大部分 OCS2 源码）：

| 文件 | 作用 |
|---|---|
| `cmake/Findament_cmake.cmake` | 提供 `ament_export_*` / `ament_package` / `ament_add_gtest` 等空宏，让 ament 风格的 OCS2 CMakeLists 在普通 CMake 下工作 |
| `cmake/Findocs2_<pkg>.cmake` | 为每个内部 OCS2 包提供 `find_package` 命中，设置 `<pkg>_FOUND` 与 `<pkg>_TARGETS = <target名>` |
| `cmake/FindBoost.cmake` | 兼容 `find_dependency(Boost COMPONENTS ...)`（默认会走 module 模式）；目标由顶层 `find_package(Boost CONFIG ...)` 用自建 BoostConfig 创建 |
| `cmake/FindqpOASES.cmake` | 只从 `third_party/install` 查找 qpOASES |
| `cmake/Findocs2_robotic_assets.cmake` | 创建 header-only interface 目标（资产包原本只有 catkin 配置） |
| 顶层 `CMakeLists.txt` | `CMAKE_PREFIX_PATH` 前置 `third_party/install`；`CMAKE_IGNORE_PREFIX_PATH=/opt/openrobots`；`FETCHCONTENT_SOURCE_DIR_*` 指向本地 BLASFEO/HPIPM 源码；`add_link_options(-Wl,--disable-new-dtags)` 用 DT_RPATH 保证传递依赖也解析到工作区库 |

### 4.2 已迁移的 OCS2 包（全部源码编译通过）

`ocs2_thirdparty`（内含 CppAD + CppADCodeGen 头文件）、`ocs2_core`、`ocs2_oc`、`ocs2_qp_solver`、
`ocs2_mpc`、`ocs2_ddp`、`ocs2_ipm`、`ocs2_sqp`（含 `blasfeo_colcon`、`hpipm_colcon`）、
`ocs2_slp`（PIPG/SLP 求解器）、`ocs2_robotic_tools`、`ocs2_pinocchio_interface`、
`ocs2_sphere_approximation`、`ocs2_centroidal_model`、`ocs2_self_collision`、
`ocs2_python_interface`（纯 C++ 库 `PythonInterface.cpp`）、`ocs2_legged_robot`、`ocs2_robotic_assets`。

注：`ocs2_python_interface` 的 pybind11 头文件 `PybindMacros.h` 保留，但未构建 Python 扩展；库本身无 Python/ROS 依赖。

### 4.3 未迁移的 OCS2 组件及评估

| 组件 | 结论 | 原因 / 若需要的迁移路径 |
|---|---|---|
| `ocs2_msgs`, `ocs2_ros_interfaces`, `ocs2_*_ros`, `ocs2_self_collision_visualization` | 不迁 | 纯 ROS 消息/节点/RViz 中间层 |
| `ocs2_mpcnet`（`ocs2_mpcnet_core` + legged_robot_mpcnet） | **暂不迁**（研究型可选） | C++ core 依赖 `pybind11`、`onnxruntime`、`ocs2_python_interface`、`ocs2_ros_interfaces`，源码包含 `MpcnetDummyLoopRos` 等 ROS 仿真封装；Python 训练端需 PyTorch/Python 包。除非要研究 learning-based MPC 策略蒸馏，否则收益低。若要做：去掉 ROS dummy 文件、用 `MujocoSim` 替换仿真接口、把 onnxruntime/pybind11 源码编进 `third_party`，并用训练脚本产出的 ONNX 策略跑闭环 |
| `ocs2_perceptive_anymal`（含 `ocs2_switched_model_interface`、terrain/plane segmentation） | 不迁 | 依赖 grid_map、ROS 点云/高程图消息、分割模块；用于感知地形 locomotion，现 MuJoCo 无地形感知输入。后续若要做感知 NMPC，需要额外引入感知栈 |
| `ocs2_raisim` | 不迁 | 依赖 RaiSim（非开源/独立物理引擎）与 ROS 封装，已被 MuJoCo 替代 |
| `ocs2_ballbot/cartpole/mobile_manipulator/quadrotor` 示例 | 不迁 | 非四足示例；算法库本身已迁移，可随时加新 example |
| `ocs2_doc`, `jenkins-pipeline` | 不迁 | 文档/CI |

`ocs2_slp` 与 `ocs2_python_interface` 是纯算法/工具库，已顺手迁入并编译（`libocs2_slp.so`、`libocs2_python_interface.so`），可用于后续对比 SLP/PIPG 求解器或写 Python 绑定。

---

## 5. 源码级补丁清单（全部记录）

除 CMake shim 外，真正修改源码的地方很少：

| 文件 | 修改 | 原因 |
|---|---|---|
| `src/legged_interface/src/constraint/SwingTrajectoryPlanner.cpp` | `#include <iostream>`、`#include <ocs2_core/misc/LoadData.h>` | 新版 OCS2 头文件不再传递包含这些头 |
| `src/legged_wbc/src/WeightedWbc.cpp`、`src/WbcBase.cpp` | `#include <boost/property_tree/info_parser.hpp>`、`<boost/property_tree/ptree.hpp>`、`<ocs2_core/misc/LoadData.h>` | 同上 |
| `src/legged_interface/include/.../LeggedInterface.h` + `src/LeggedInterface.cpp` | `getSelfCollisionConstraint` 增加 `urdfFile` 参数；`PinocchioGeometryInterface` 改用带 `urdf_path` 的 4 参数构造 | 新版 OCS2/pinocchio 不再用已废弃的 `urdf::exportURDF` 重建几何；旧 `PinocchioInterface` 由 URDF 模型树构造时没有缓存 XML 字符串 |
| `third_party/ocs2/ocs2_sqp/blasfeo_colcon/CMakeLists.txt`、`hpipm_colcon/CMakeLists.txt` | `BLASFEO_DOWNLOAD_DIR`/`HPIPM_DOWNLOAD_DIR` 改为 `LEGGED_BLASFEO_SRC_DIR`/`LEGGED_HPIPM_SRC_DIR` | 使用工作区 vendored 源码替代 configure 时联网 git clone |
| `third_party/ocs2/ocs2_robotic_assets/include/.../package_path.h` | 由 `.h.in` 在 CMake configure 时生成 | 去掉其 catkin 构建脚本后需要生成 `getPath()` 头文件 |
| `third_party/ocs2/ocs2_self_collision` / `ocs2_pinocchio_interface` | 未改源码 | 通过 `coal` 3.0.4 作为 pinocchio 碰撞后端运行 |

---

## 6. 状态估计迁移细节

* `StateEstimateBase`：删掉 `ros/ros.h`、`realtime_tools`、`nav_msgs/geometry_msgs` 发布器；接口由
  `update(const ros::Time&, const ros::Duration&)` 改为 `update(scalar_t time, scalar_t period)`。
  保留 ZYX 欧拉角/`quatToZyx`、`updateAngular`、`updateLinear`、`updateJointStates` 数学。
* `KalmanFilterEstimate`：删掉 `tf2_ros`、`ros::Subscriber`（`/tracking_camera/odom/sample`）、
  `getOdomMsg`/`publishMsgs`/`updateFromTopic`；保留完整线性 KF 预测/更新方程与所有噪声参数
  （`task.info` 的 `kalmanFilter.*`）。新增 `updatePositionEstimate()` 用于可选位置校正。
* `FromGroundTruthEstimate`：替代原 cheater 的 `FromTopicStateEstimate`，由 `MujocoSim` 直接喂入
  真值 base 四元数、位置、世界系角速度（`R*gyro_local`）、世界系线速度；通过 CLI 第 6 个参数 `gt` 启用。
* 无 ROS 环境下的 IMU 约定与原 `LeggedHWSim` 一致：
  * 四元数：`Eigen::Quaterniond(w,x,y,z)`（MuJoCo free joint qpos 顺序 w,x,y,z；原 ROS IMU 是 x,y,z,w，已在适配层转换）
  * 角速度：机体坐标系（MuJoCo `gyro` 传感器）
  * 线加速度：比力（proper acceleration / specific force），KF 中 `R * a_local + g` 得到世界加速度（MuJoCo `accelerometer` 传感器）
  * 接触：`mjData.contact` 中足部碰撞几何与地面的法向接触力 `> 0.5 N` 记为 true，顺序 `LF, LH, RF, RH`

---

## 7. 控制主循环迁移细节（`apps/run_sim.cpp`）

与原 `LeggedController` 等价的关键流程：

1. `LeggedInterface(taskFile, urdfFile, referenceFile)` + `setupOptimalControlProblem(...)`
2. `SqpMpc` + `CentroidalModelRbdConversions` + `PinocchioEndEffectorKinematics`
3. `MPC_MRT_Interface::initRollout(&leggedInterface->getRollout())`
4. `mpc->getSolverPtr()->setReferenceManager(leggedInterface->getReferenceManagerPtr())`（替代 `RosReferenceManager`）
5. 添加 `GaitReceiver` 为 `SolverSynchronizedModule`（替代 `ocs2_legged_robot_ros::GaitReceiver`）
6. 启动顺序：
   * 初始 observation 清零 → `updateStateEstimation(0, dt)` → `input=0` → `mode=STANCE`
   * 构造 `TargetTrajectories` 并 set 到 reference manager
   * 循环 `advanceMpc()` 直到 `initialPolicyReceived()`
   * 若指定步态名（如 `trot`）：`gaitReceiver->setGait(gait.info, name)`
   * 启动 MPC 后台线程（按**仿真步**驱动：主循环每隔 `round(1/(dt*mpcDesiredFrequency_))` 步（默认 500Hz/100Hz=5 步）用 condition_variable 请求一次 `advanceMpc()`，不依赖墙钟，避免可视化渲染拖慢主循环时 MPC 与仿真时钟失步）
   * 若带 `view` 参数：创建 `MujocoViewer`（封装 MuJoCo 原生 `mujoco::Simulate`，passive 模式；通过 `libsimulate.a` 打开完整 simulate 界面：菜单/侧栏/模型树/模型选项）
7. 主循环 500Hz（`dt = model.opt.timestep = 0.002`）：
   * `updateStateEstimation`
   * 若有速度指令：每步重算 `cmdVelToTargetTrajectories` 并 `setTargetTrajectories`（reference manager 内部 `BufferedValue` 线程安全）
   * `mpcMrtInterface->setCurrentObservation` → `updatePolicy` → `evaluatePolicy`
   * `wbc->update(optimizedState, optimizedInput, measuredRbdState, plannedMode, dt)` 取 `tau = x.tail(12)`
   * `posDes = centroidal_model::getJointAngles(optimizedState, info)`、`velDes = getJointVelocities(...)`
   * 安全层检查失败则停止
   * 关节指令严格复刻原版 `setCommand(posDes, velDes, kp=0, kd=3, ff=torque)`：
     `tauCmd(j) = 0*(posDes - q) + 3*(velDes - dq) + torque(j)`（与 `LeggedHWSim::writeSim` 公式一致）
   * `sim.setJointTorques(tauCmd)` → `sim.step()`
   * 若启用 `view`：物理步进前后短暂持有 `Simulate::mtx`，每 ~16ms 调用 `MujocoViewer::sync()`（`Simulate::Sync()`）把 `mjModel/mjData` 状态同步给后台渲染线程；界面为标准 MuJoCo simulate 菜单/面板/模型树，关闭窗口结束程序
   * 主循环带真实时间节拍（`steady_clock sleep_until`）；当渲染/CPU 导致落后于墙钟时允许快速追赶（`steps<=0` 时持续运行直到窗口关闭）
8. `GaitReceiver::preSolverRun`：在 MPC horizon 末尾 `finalTime .. finalTime + (finalTime-initTime)`
   执行 `gaitSchedule->insertModeSequenceTemplate(...)`；步态定义来自 `config/a1/gait.info`（`stance/trot/...`）

---

## 8. MuJoCo 替代 Gazebo

### 8.1 模型生成

1. 原 `legged_unitree_description/urdf/robot.xacro` 用 ROS2 `xacro` 渲染（无需 ROS 运行时，只需
   ament 包索引可找到 `legged_unitree_description`，通过临时 `AMENT_PREFIX_PATH` 软链实现）：
   ```
   AMENT_PREFIX_PATH=config/assets/ament_prefix:/opt/ros/humble xacro .../robot.xacro robot_type:=a1 > config/assets/a1.urdf
   ```
   生成的 URDF 中关节名 `LF_HAA/HFE/KFE, LH_..., RF_..., RH_...` 与 OCS2/legged_control 完全一致。
2. `tools/urdf2mjcf.py` 将 URDF 转为 `config/assets/a1.xml`：
   * 根 link `base` 加 `<freejoint name="root"/>` 与初始高度 `pos="0 0 0.3208"`（按 `reference.info` 的
     `defaultJointState` 正运动学算出足心高度）
   * link inertial 转为 `<inertial pos mass fullinertia>`（URDF rpy 均为 0，忽略四元数）
   * 4 类碰撞几何：box（尺寸减半）、cylinder（长度减半）、sphere 原样；视觉 mesh 未转入（物理仿真不需渲染）
   * revolute 关节转为 `<joint type="hinge" axis range>`；fixed 关节无 joint 节点
   * 12 个力矩电机 `<motor ctrlrange="-33.5 33.5">`（与 `task.info` `torqueLimitsTask` 一致）
   * `<sensor>`：`imu_quat` (framequat)、`imu_gyro`、`imu_acc` (accelerometer) 位于 base 的 `imu` site
   * `<option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>`；地面 friction 0.7
3. `src/sim/MujocoSim`：加载 MJCF、按名字映射关节/电机、读取 qpos/qvel/传感器、`mj_contactForce`
   判定四个足碰撞 geom 接触、写 `ctrl` 执行 `mj_step`。

### 8.2 与原 Gazebo 约定的对齐

| 量 | 原 `LeggedHWSim` | 新 `MujocoSim` |
|---|---|---|
| 关节力矩 | `kp*(posDes-pos)+kd*(velDes-vel)+ff` | 同样公式在 `run_sim` 中实现，仿真直接施加力矩 |
| IMU 四元数 | x,y,z,w | Eigen/MuJoCo w,x,y,z 转 Eigen 后传入，语义一致 |
| 角速度 | 机体系 | MuJoCo `gyro` 机体系 |
| 线加速度 | `RelativeLinearAccel - R^T g`（比力） | MuJoCo `accelerometer`（比力） |
| 接触 | Gazebo contact manager | `mj_contactForce` 法向力 >0.5N |

---

## 9. 第三方库源码化（无本机预装依赖）

所有源码在 `third_party/src/`，安装前缀 `third_party/install/`，构建脚本 `scripts/build_thirdparty.sh`。

| 库 | 版本 / commit | 关键构建选项 | 用途 |
|---|---|---|---|
| Eigen | 3.4.0 (tag) | 头文件安装 | 线性代数 |
| Boost | 1.85.0 (tar) | b2 构建 `system,filesystem,serialization,thread,chrono,regex,atomic,date_time,log`（含 `log_setup`）；脚本生成 BoostConfig.cmake | OCS2/pinocchio/coal/本工程 |
| tinyxml2 | 9.0.0 (tag) | 共享库 | urdfdom XML 解析 |
| console_bridge | 1.0.2 (tag) | 共享库 | urdfdom 日志 |
| urdfdom_headers | 1.1.0 (tag) | 头文件 | URDF 模型结构 |
| urdfdom | 4.0.0 (tag) | 共享库 | URDF 解析（pinocchio/OCS2） |
| assimp | v5.2.2 (tag) | 共享库，关闭所有 importer/exporter/tests/tools；`ASSIMP_BUILD_ZLIB=ON` | coal 网格加载依赖 |
| coal (= hpp-fcl 后继) | v3.0.4 (tag) | `BUILD_PYTHON_INTERFACE=OFF`，`octomap` 禁用（`CMAKE_DISABLE_FIND_PACKAGE_octomap=TRUE`） | 碰撞/距离计算，驱动 OCS2 self-collision 8 对约束 |
| pinocchio | v4.1.0 (tag) | `BUILD_WITH_URDF_SUPPORT=ON`，`BUILD_WITH_COLLISION_SUPPORT=ON`，CasADi/Autodiff/Codegen/Python/OpenMP/visualizers 全 OFF；编译需 `PIN_JOBS=2` 防 OOM | 刚体动力学/运动学/质心模型 |
| qpOASES | 3.2.2, commit `268b2f26`（与 legged_control 的 FetchContent 相同） | 共享库，无 examples | WBC QP 求解 |
| BLASFEO | commit `38f790e2d49bfe3321da78ab5eefcaf37c7e1ead` | OCS2 的 `blasfeo_colcon` 构建（源码本地化，`X64_AUTOMATIC`） | SQP QP 线性代数 |
| HIPPM | commit `196a8e6cbcb1378ce457003a3df5533cbb26d478` | OCS2 的 `hpipm_colcon` 构建（AVX） | SQP QP 求解 |
| MuJoCo | 4.2.0 (tag) | `MUJOCO_BUILD_SIMULATE=ON`（安装 `libsimulate.a` 原生 UI 库 + `simulate` 可执行文件），EXAMPLES/STUDIO/TESTS OFF，`MUJOCO_WITH_USD=OFF`；FetchContent 依赖取自 `third_party/src/mujoco_deps/{ccd,lodepng,marchingcubecpp,miniz,qhull,tinyobjloader,tinyxml2}`（GLFW 取自 `third_party/src/glfw`） | 物理仿真 + **MuJoCo 原生 simulate 界面**（passive 模式嵌入 `run_sim`） |
| GLFW | 3.4.0 (tag) | 源码编译共享库；`GLFW_BUILD_X11=ON`、`GLFW_BUILD_WAYLAND=OFF`、examples/tests/docs OFF；同时作为 MuJoCo simulate 的本地 FetchContent 源码（`FETCHCONTENT_SOURCE_DIR_GLFW3`） | `run_sim ... view` 与 MuJoCo simulate 的窗口/OpenGL 上下文（平台后端链接系统 X11/OpenGL 图形栈，属 OS 图形接口，非算法库） |
| OCS2 | `legubiao/ocs2_ros2` `ros2` 分支 commit `299ba517` 的 ROS 无关子集 | 见 §4 | NMPC/OCP/SQP/SLP |
| CppAD / CppADCodeGen | OCS2 自带 `ocs2_thirdparty/include` | 头文件 | OCS2 自动微分与运行时 CppAD 代码生成 |

### 9.1 隔离机制与验证

* 顶层 CMakeLists 将 `third_party/install` 前置进 `CMAKE_PREFIX_PATH`，并把 `/opt/openrobots` 加入
  `CMAKE_IGNORE_PREFIX_PATH`；所有 `find_package`（Eigen3/Boost/pinocchio/urdfdom/coal/mujoco/qpOASES）
  均命中工作区前缀（可通过 `build/compile_commands.json` 检查：无 `/opt/openrobots`、`/opt/ros`、`/usr/include/eigen3` 等外部头路径）。
* 链接阶段使用 `-Wl,--disable-new-dtags` 生成 `DT_RPATH`（传递生效），解决同 SONAME 场景下
  `liburdfdom_model.so → libconsole_bridge.so/libtinyxml2.so` 被解析到系统副本的问题。
* 为方便日常使用，`scripts/env.sh` 把上述清理/设置自动化（`source scripts/env.sh` 一次即可，
  自动移除 `/opt/openrobots`、`/opt/ros` 路径污染、前置工作区库、加入 `PATH`、配置 WSLg 显示变量与软渲染）。
* 验证：
  ```
  source scripts/env.sh
  ldd build/apps/run_sim | grep -v legged_mujoco   # 或 env -i PATH=/usr/bin:/bin ldd ...
  ```
  只剩 `libstdc++.so.6 / libm.so.6 / libgcc_s.so.1 / libc.so.6 / libgomp.so.1 / ld-linux`（编译器运行时），
  其余全部指向 `legged_mujoco/third_party/install/lib` 或 `build/...`。
* 机器上仍需：C++17 编译器、CMake ≥ 3.16、make/ninja、Python3（`tools/urdf2mjcf.py` 与构建辅助）、
  g++（OCS2 运行时 CppAD 代码生成需要，首次运行生成 `lib*.so` 到 `log/cppad/a1/` 并缓存；
  所有运行输出重定向到 `log/run_sim_*.log`，OCS2 SQP 日志写到 `log/sqp/`，均由 `run_sim.cpp` 在启动时配置）。
  `xacro` 仅在重新生成 URDF 时需要（仓库已包含生成好的 `config/assets/a1.urdf/a1.xml`）。

---

## 10. 验证记录

| 测试 | 命令 | 结果 |
|---|---|---|
| 编译 | `bash scripts/build_thirdparty.sh` + 顶层 cmake build | 所有 20+ 目标编译通过（含 `ocs2_slp`、`ocs2_python_interface`） |
| 站立 5s | `./build/apps/run_sim 2500` | base_z ≈0.3298m，姿态误差 <0.05°，四足接触 1111，KF 高度 0.3315m，max|tau| 5.8N·m |
| 原地 trot | `./build/apps/run_sim 1500 trot 0 0 0` | 接触相 1001(LF+RH) / 0110(LF? 顺序LF,LH,RF,RH → 0110 即 RF+LH) 交替，稳定 |
| 前进 0.3m/s | `./build/apps/run_sim 3000 trot 0.3 0 0` | 5.5s 前进 ≈1.57m（均速≈0.33m/s），躯干高≈0.313m，pitch/roll<0.02rad，最大力矩≈21N·m |
| 真值估计器 | `./build/apps/run_sim 3000 trot 0.3 0 0 gt` | 位置估计与真值一致（误差 <1mm） |
| WBC 单测 | `./build/apps/test_hoqp` | `HoQp two-task test: PASS` |
| 运行时隔离 | clean env (`env -i PATH=/usr/bin:/bin`) 运行 + ldd | 无 `/opt/openrobots`、`/opt/ros` 或系统 Boost/urdfdom 等依赖 |
| SQP 性能 | 首次/后续 | SQP ≈4.7ms/次（100Hz 仿真步驱动可实时运行） |
| 原生可视化窗口 | `source scripts/env.sh && ./build/apps/run_sim 1500 trot 0.3 0 0 view` | 打开 MuJoCo 原生 `simulate` UI（菜单/左右面板/模型树/控制滑块）；trot 行为与无窗口一致；`scripts/env.sh` 自动处理 WSLg 显示变量并在 WSL 下默认 `LIBGL_ALWAYS_SOFTWARE=1`（避免默认 D3D12 GL 路径慢/退出崩溃）；软件 GL 下 1.5s 仿真墙钟约 3.4s |
| 环境初始化脚本 | `source scripts/env.sh` | 自动清理 `/opt/openrobots`/`/opt/ros` 的库路径污染、前置工作区库路径、加入 `run_sim` 到 `PATH`、配置 WSLg 显示环境 |

---

## 11. 已知限制与后续演进

1. **可视化已内置原生界面**：`run_sim ... view` 通过 `libsimulate.a` 的 passive 模式打开 **MuJoCo 原生 simulate 窗口**（菜单、选项面板、模型树、滑块等）；物理仍由 `run_sim` 驱动。未提供 CSV 录制 / 轨迹回放 / 自定义三轴曲线窗（可用 `Simulate` 的 user figures/text 扩展）。WSL2 下 `scripts/env.sh` 默认启用 `LIBGL_ALWAYS_SOFTWARE=1`，避免 WSLg 默认 GL 路径性能差及退出时崩溃。
2. **未迁移 ROS2 接口**：算法核心是纯 C++ 库，后续若要 ROS2 部署，可把 `run_sim.cpp` 循环包进 ros2_control 的 `ControllerInterface`/hardware interface，核心算法无需改动。
3. **仅支持 A1（a1 配置）**：`go1` 的 task/reference/gait 配置已复制，但 `run_sim` 目前硬编码 a1 路径与 URDF/MJCF 文件名；要跑 Go1 需生成 `go1.urdf/xml` 并改路径（见使用文档）。
4. **无真机硬件层**：原 `legged_hw`/`legged_unitree_hw` 按需求排除。原因是前者是 ROS1 `ros_control` 接口 + `controller_manager` 循环，后者是 Unitree SDK UDP 驱动且只能真机验证。若要接实机：建议新建 ROS-free `HardwareInterface`（`read()/write()` + joint/IMU/contact 数据约定与 `MujocoSim` 相同），把 `UnitreeHW` 的 `setupJoints/setupImu/setupContactSensor/read/write` 移植到该接口，并在 `run_sim` 的主循环中把 `MujocoSim` 替换为硬件实现；也可后续再接回 `ros2_control` 的 hardware_interface。
5. **OCS2 高级研究组件未迁**：`ocs2_mpcnet`（需 onnxruntime/pybind11/ROS dummy loop/PyTorch 训练）、`ocs2_perceptive_*`（需 grid_map/感知输入）、`ocs2_raisim`（专有仿真）。如需要可按 §4.3 路线单独补。
6. **CppAD 运行时编译**：首次运行依赖 g++ 写 `log/cppad/a1`（代码中 `setModelFolderCppAd` 覆盖了 `task.info` 的原路径）；若目标环境不允许运行时编译，需预先编译好 CppAD 库并打包 `modelFolderCppAd`。
7. **依赖源码体积**：`third_party/src` 约 2.1GB（其中 Boost 945MB、pinocchio 625MB）；可按需裁剪 Boost doc/tools 或保留为离线源快照。
