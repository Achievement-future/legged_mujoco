# 运控工程标准化开发参考

> 以 `apps/run_sim.cpp` + 模块化核心 `src/legged_controller/LeggedControllerCore` 为参考蓝本，结合本项目既有文档与架构，
> 给出一套可复制的“模块化运动控制开发标准”。当前工程已把所有核心算法/求解器/规划器通过模块边界显式调用：
> `src/legged_api`（公共契约）、`src/legged_interface`（OCS2 OCP）、`src/legged_estimation`（Pinocchio/Eigen KF）、
> `src/legged_wbc`（qpOASES QP）、`src/legged_controller`（OCS2 SQP/HPIPM/BLASFEO、coal 自碰撞、目标/步态/安全 + `LeggedControllerCore`）、
> `src/sim`（MuJoCo）、`examples/solvers`（Eigen/BLASFEO/HPIPM/qpOASES/Pinocchio/coal 直接示例）。
> 建议先读 §1 的实际工程示例，再对照 §2 的核心控制器讲解，最后按 §4 的流程开发新功能。
>
> 相关文档：`docs/LOCOMOTION_CONTROL_TUTORIAL.md`（算法与 third_party 学习地图）、
> `docs/SOLVER_FOUNDATIONS.md`（Eigen/BLASFEO/HPIPM/qpOASES 基础）、
> `docs/USAGE_DEVELOPMENT.md`（构建/运行/配置）、`docs/MIGRATION.md`（迁移记录）。

---

## 1. 从一个具体的实际工程示例开始：A1 关节 PD 站立控制器

### 1.1 需求定义（真实工程小任务）

**目标**：为 A1 增加一个独立、轻量的“关节空间 PD 站立保持”控制器，用于硬件/仿真初期调试、作为后续复杂控制器的 fallback。

**约束与边界**：
- 机器人本体/动力学/摩擦/接触/IMU/环境 **复用** 通用 MuJoCo 平台层（本独立示例内带一份 `MujocoSim`/`MujocoViewer` 本地拷贝）与 `config/assets/a1.xml`；
- 原生 MuJoCo `simulate` 窗口/日志/机器人默认参数沿用同一标准约定与独立的 `config/a1/reference.info`；
- 整个示例做成 **独立 CMake 工程** 放在 `examples/modular_controller/`，自行配置/编译/运行，不引用根工程 `src/` 与 `apps/` 的任何代码；
- 控制器算法必须是**纯 C++ 模块**，不依赖 MuJoCo / OCS2 / GLFW / ROS，方便单元测试与迁移到真机；
- 控制器输入是预处理后的传感器观测，输出是平台层可直接执行的关节指令；
- 支持命令行可调 `kp/kd`、可选 `view` 窗口、500Hz 实时循环、基础安全保护、日志落盘。

### 1.2 最终模块结构

```
examples/modular_controller/                  # 独立 CMake 工程（不引用根工程 src/、apps/）
├── CMakeLists.txt                            # 仅 find Eigen3 / mujoco / glfw3 + libsimulate.a
├── README.md
├── include/
│   ├── example_controller/                   # 纯算法模块头文件（仅 Eigen）
│   │   ├── Observation.h                     # 平台无关输入契约（本独立工程自带）
│   │   ├── ControlCommand.h                  # 平台无关输出契约（本独立工程自带）
│   │   └── JointPdStandController.h          # 控制器接口/配置
│   └── sim/                                  # 通用 MuJoCo 平台层（本地拷贝）
│       ├── MujocoSim.h
│       └── MujocoViewer.h
├── src/
│   ├── JointPdStandController.cpp            # 纯算法实现（PD + 限幅，仅 Eigen）
│   ├── MujocoSim.cpp
│   └── MujocoViewer.cpp
├── app/run_pd_stand.cpp                      # 薄壳：平台适配 + 主循环 + 本地配置解析
└── config/                                   # 独立机器人配置/模型
    ├── a1/reference.info                     # defaultJointState（app 内极简解析，无 OCS2 依赖）
    └── assets/a1.xml
```

依赖关系（单向、清晰）：

```
examples/modular_controller (独立 CMake 工程)
  run_pd_stand (app) ──► example_controller (纯算法库，仅 Eigen3::Eigen)
          ├──► standalone_sim (MujocoSim + 可选 MujocoViewer；Eigen/MuJoCo/GLFW/libsimulate.a)
          └──► 本地 config/a1/reference.info（app 内 loadDefaultJointState 解析，不依赖 OCS2）

根工程完整栈（独立于上面的示例）：
run_sim (app) ──► legged_controller (LeggedControllerCore + 目标/步态/安全) ──► legged_api
                        ├──► legged_interface (OCS2 OCP; self-collision via coal/pinocchio)
                        ├──► legged_estimation (Eigen + Pinocchio KF/GT)
                        ├──► legged_wbc (qpOASES QP)
                        └──► ocs2_sqp/mpc/... (HPIPM + BLASFEO QP backend)
run_sim (app) ──► sim (MujocoSim + 可选 MujocoViewer)
```

### 1.3 逐文件讲解

#### （1）`Observation.h`：算法输入契约

```cpp
struct Observation {
  double time = 0.0;
  Eigen::VectorXd jointPosition;   // 12, order LF_HAA..RH_KFE
  Eigen::VectorXd jointVelocity;   // 12
  Eigen::Quaterniond baseOrientation = ...;  // w,x,y,z
  Eigen::Vector3d gyroBody = ...;            // rad/s, body frame
  Eigen::Vector3d accelBody = ...;           // specific force, body frame
  std::array<bool, 4> contacts{};            // LF, LH, RF, RH
};
```
规范要点：
* 所有 **坐标/顺序约定** 写进注释并在实现中保持：关节顺序 `LF_HAA/HFE/KFE, LH,..., RF,..., RH...`；四元数 `(w,x,y,z)`；角速度机体系；加速度是“比力”（与 KF/原 `LeggedHWSim` 一致）；接触顺序 `LF,LH,RF,RH`。
* `Observation` 是**预处理后的数据**：独立示例中定义在 `examples/modular_controller/include/example_controller/Observation.h`（命名空间 `legged::example`，与根工程完整栈的 `src/legged_api/Observation.h` 完全解耦、字段约定保持一致）；传感器原始数据到该结构的转换属于平台适配/预处理层（`examples/modular_controller/app/run_pd_stand.cpp` 的 `makeObservation`，或 `LeggedControllerCore::updateStateEstimation`）。
* 新控制器如果需要额外量（例如足端里程计、接触力、估计基座位置），优先扩展本结构或另建 controller-specific `Observation`，**不要** 在算法类里直接 `#include <mujoco/...>` 或读全局变量。

#### （2）`ControlCommand.h`：算法输出契约

```cpp
struct ControlCommand {
  Eigen::VectorXd jointTorque;     // 12，力矩前馈
  Eigen::VectorXd positionDesired; // 可选：hybrid PD 语义
  Eigen::VectorXd velocityDesired;
  double kp = 0.0, kd = 0.0;
};
```
* 示例控制器只用 `jointTorque`（直接力矩控制）；同时保留 hybrid 字段，是为了兼容 `legged_control` 的
  `tau = kp*(posDes-q) + kd*(velDes-dq) + ff` 语义（见 §2.3 与 `LeggedControllerCore::update`）。平台层可根据自身能力选择使用哪组字段。
* 力矩限幅放在**控制器输出**（算法安全）和平台层**均可**做；示例中两边都做了（控制器内 clamp 到 `torqueLimit`，app 再兜底 clamp），是双保险的写法。

#### （3）`JointPdStandController.{h,cpp}`：纯算法实现

```cpp
struct JointPdStandConfig {
  Eigen::VectorXd defaultJointPosition;  // 12
  double kp = 40.0;
  double kd = 1.5;
  double torqueLimit = 33.5;
};

class JointPdStandController {
 public:
  explicit JointPdStandController(JointPdStandConfig config);
  void reset(const Observation& observation);
  ControlCommand update(const Observation& observation, double dt);
 private:
  JointPdStandConfig config_;
  Eigen::VectorXd targetJointPosition_;
};
```
实现：
```cpp
cmd.jointTorque(i) = clamp(kp * (targetJointPosition_(i) - obs.jointPosition(i))
                           - kd * obs.jointVelocity(i), -torqueLimit, torqueLimit);
```
工程规范：
* **纯算法库**：`examples/modular_controller/CMakeLists.txt` 中 `example_controller` 目标只 `target_link_libraries(... PUBLIC Eigen3::Eigen)`。没有 MuJoCo/OCS2/GLFW/Boost 头文件，也不引用根工程 `src/`。
* **生命周期清晰**：`reset(obs)` 初始化内部状态；`update(obs, dt)` 无副作用/不阻塞；输入维度不匹配抛 `std::invalid_argument`（快速失败）。
* **参数可配置**：通过构造函数传入 `Config` 结构体，不在实现里写魔法常数；配置加载留在 app/配置层。
* **可单元测试**：`Observation` 手动构造即可测试 `update` 的力矩计算/限幅；无需启动 MuJoCo。可在独立工程内新增 `tests/test_example_controller.cpp`（无 gtest 风格参考 `apps/test_hoqp.cpp`）。
* **安全性**：输出限幅；`run_pd_stand.cpp` 再加姿态/高度安全守卫。

#### （4）`examples/modular_controller/app/run_pd_stand.cpp`：薄壳（Composition Root）

按标准顺序阅读该文件（约 230 行）：

1. **参数解析**：`run_pd_stand <steps> [kp] [kd] [view]`；`steps<=0` 持续运行；默认 `kp=40, kd=1.5`。
2. **日志重定向**：所有 stdout/stderr 写到 `log/run_pd_stand_<时间戳>.log`，更新 `log/latest.log` 符号链接；终端只打印日志路径（与 `run_sim` 同一标准约定）。
3. **配置加载**：读取本地 `config/a1/reference.info` 的 `defaultJointState`（app 内极简 `loadDefaultJointState` 解析 `(i,0) value` 行，无 OCS2/Boost 依赖）。
4. **平台初始化**：
   ```cpp
   MujocoSim sim(mjcfFile, jointNames, 0.3208);
   sim.reset(defaultJointPosition);
   const double dt = sim.timestep();  // 0.002s -> 500Hz
   // 可选：MujocoViewer（原生 simulate UI, passive 模式）
   ```
   机器人模型/环境/接触/IMU 全部来自 `config/assets/a1.xml`，app 不改物理参数。
5. **算法模块构造**：`JointPdStandConfig config{...}; JointPdStandController controller(config);` —— 算法只拿到自己的配置，不知道 MuJoCo 存在。
6. **传感器预处理 lambda `makeObservation(t)`**：从 `MujocoSim` 读取 `jointPositions/jointVelocities/imu()/contacts()` 填成 `Observation`。以后接真实机器人时，**只替换这个 lambda/预处理层**，控制器代码无需改。
7. **主循环（500Hz 实时节拍）**：
   * `sleep_until(targetTime)` 保持仿真/控制真实时间节拍（<=50ms 落后时只睡 10us 追赶）；
   * `obs = makeObservation(time)` → `cmd = controller.update(obs, dt)`；
   * 平台执行：`sim.setJointTorques(tauCommand); sim.step();`；
   * 若启用 viewer：步进时 `viewer->lock()` 防数据竞争；约 60Hz 调 `viewer->sync()`；窗口关闭则退出；
   * 每 250 步打印 base 位置/姿态/接触/max|tau|；简单安全守卫（base 过低或俯仰角过大时停止）。
8. **退出**：打印 Done；viewer 析构安全关闭（`MujocoViewer` 内部 `Simulate::exitrequest` + join）。

### 1.4 构建、运行与预期结果（独立工程）

本示例是 `examples/modular_controller/` 下的**独立 CMake 工程**，不参与根工程 `build/`，也不依赖根工程 `src/`/`apps/`；
只复用根目录 `third_party/install` 里的通用库（MuJoCo/GLFW/Eigen/`libsimulate.a`，可用 `-DMODULAR_VENDOR_PREFIX=...` 覆盖）。

```bash
cd legged_mujoco
source scripts/env.sh
# 若无 third_party/install，先在根目录执行一次 bash scripts/build_thirdparty.sh

# 独立配置 + 编译（产物在 examples/modular_controller/build/）
cmake -S examples/modular_controller -B examples/modular_controller/build
cmake --build examples/modular_controller/build -j4

# 无窗口 3 秒
./examples/modular_controller/build/run_pd_stand 1500
cat examples/modular_controller/log/latest.log
# 原生 MuJoCo 窗口（WSL2 下 env.sh 已自动设置 LIBGL_ALWAYS_SOFTWARE=1）
./examples/modular_controller/build/run_pd_stand 1500 60 2.0 view
```
实测（`kp=40, kd=1.5`，3 秒）：base 高度稳定在 ≈0.313 m（初始 0.3208，轻微静 sag），pitch/roll ≈0.02~0.04 rad，
四足持续接触 `1111`，max|tau| ≈6.8 N·m（远低于 33.5 限幅）。这说明模块边界工作正常，且是一个真实可用的
“纯算法库 + 薄壳应用” 模板。

### 1.5 这个示例教给我们的模块化开发结论

* **示例是独立工程**：`examples/modular_controller/` 自带 CMake、契约头文件、平台层拷贝与配置，不混入根工程 `src/`/`apps/`，可直接整体复制为新项目；
* **算法层不依赖平台**：`example_controller` 可以独立编译/测试，未来迁到真机或 ROS2 只需换 app/预处理层；
* **平台层通用可复用**：`MujocoSim`/`MujocoViewer` 不因算法改变；
* **app 只做编排**：参数→日志→配置→平台→算法→循环→安全→退出；
* **每个接口有明确的数据契约和生命周期**；
* **从最小闭环开始，再逐步加功能**；不要一上来把所有 OCS2/WBC/估计器都塞进一个 `main`。

---

## 2. 完整栈核心 `LeggedControllerCore` 与 `apps/run_sim.cpp` 逐段讲解（参考蓝本）

> **模块化现状**：算法/求解器/规划器/线程逻辑已经全部从 `run_sim.cpp` 抽到
> `src/legged_controller/include/legged_controller/LeggedControllerCore.h` 与
> `src/legged_controller/src/LeggedControllerCore.cpp`；`apps/run_sim.cpp` 现在是薄壳（CLI、日志、MuJoCo 平台 I/O、
> 可选 viewer、循环节拍、状态打印）。下面的 2.2~2.13 讲解对应 **`LeggedControllerCore` 中的实现**，
> 并在平台/app 相关处说明 `run_sim.cpp` 的对应动作。两个文件对照阅读即可理解完整工程。
> 行号会随维护变化，以函数/对象名为准。

### 2.1 总览：`run_sim` + `LeggedControllerCore` 的职责

**`LeggedControllerCore`（平台无关，无 MuJoCo/GLFW/ROS 依赖）**：
1. 组装 OCS2 NMPC（`LeggedInterface` + `SqpMpc` + `MPC_MRT_Interface`）、状态估计（KF/GT）、
   WBC（`WeightedWbc`/`HierarchicalWbc`，qpOASES）、`SafetyChecker`、`TargetTrajectoriesCommand`、`GaitReceiver`；
2. `reset(Observation, dt)`：初始观测/状态、目标轨迹、等待初始策略、可选初始步态、启动 MPC 后台线程；
3. `update(Observation, dt) -> ControlCommand`：状态估计 → 目标更新 → 策略求值 → WBC → 安全 → hybrid 指令；
4. 管理 MPC 后台线程生命周期（析构停止/join）。

**`apps/run_sim.cpp`（薄壳 Composition Root + 平台调度）**：
1. 解析命令行（含 `gt`/`view`/`hier` 标志）；
2. 初始化 `log/` 日志目录并重定向 stdout/stderr；
3. 读取机器人默认关节角、创建 `MujocoSim`、可选 `MujocoViewer`；
4. 构造 `LeggedControllerCore` 并 `setCmdVel` / `reset`；
5. 500Hz 循环：从 `MujocoSim` 填 `Observation` → `core.update()` → 按通用 hybrid 公式得到力矩 →
   平台执行（viewer 锁 + step + 同步）→ 节流打印；
6. 异常/安全退出与清理。

### 2.2 头文件与依赖（`LeggedControllerCore.cpp` / `run_sim.cpp`）

* `LeggedControllerCore.cpp`（算法/核心层）包括：
  - `<Eigen/Dense>`；
  - OCS2：`ocs2_centroidal_model/*`（状态转换/映射）、`ocs2_mpc/*`（`MPC_MRT_Interface`/`SystemObservation`）、
    `ocs2_pinocchio_interface/*`（足端运动学）、`ocs2_sqp/SqpMpc.h`（SQP+HPIPM 求解器）、`ocs2_core`/`ocs2_legged_robot` 类型；
  - 本工程算法库：`legged_interface/LeggedInterface.h`、`legged_estimation/*`、`legged_wbc/*`、`legged_controller/{GaitReceiver,SafetyChecker,TargetTrajectoriesCommand}.h`、`legged_api/*`；
  - 标准库线程/计时/文件系统。
* `run_sim.cpp`（薄壳）包括：`legged_controller/LeggedControllerCore.h`、`sim/MujocoSim.h`、可选 `sim/MujocoViewer.h`、
  `ocs2_core/misc/LoadData.h`（只读取 `defaultJointState`）、标准库日志/时间/文件路径。
* 规范：**应用层**可以 include 所有模块；**算法库自身**不得反向 include 应用层或 `sim`。详见 §3。

### 2.3 命令行解析（`main` 开头）

* 默认 `steps=2500`（500Hz×5s）；`steps<=0` 表示一直运行直到 viewer 关闭。
* 标志 `gt`（真值估计器）和 `view`/`viewer`（原生 MuJoCo UI）可以在任意位置；其余按顺序解析为
  `steps gait vx vy wz`。
* 注意 `cmdVel` 是 4 维 `[vx,vy,vz,wz]`，但当前只用 `vx/vy/wz`；`gaitName` 为空时保持 STANCE。
* 扩展建议：新工程可用配置文件（如 `config/<robot>/run.info`）或 CLI 解析库替代手写位置解析，但保持向后兼容已有参数。

### 2.4 日志与输出目录（关键约定，位于 `run_sim.cpp`）

```cpp
projectDir = LEGGED_MUJOCO_SOURCE_DIR;
logDir     = projectDir + "/log";
sqpLogDir  = logDir + "/sqp";
cppadDir   = logDir + "/cppad/a1";
```
* 创建目录，生成 `run_sim_<YYYYMMDD_HHMMSS>.log`；
* 终端先打印一行日志路径；随后把 **stdout 和 stderr 的 fd** 用 `dup2` 重定向到该文件（捕获 C++ iostream
  与 C printf/库日志/子进程输出），并更新 `log/latest.log` 符号链接；
* OCS2 的 SQP 迭代日志通过 `setSqpLogFilePath(sqpLogDir+"/")`；CppAD 生成缓存通过 `setModelFolderCppAd(cppadDir)`；
* 如果日志文件打开失败则给出错误并继续终端输出（不阻塞主流程）。
* 阅读 `log/latest.log` 即可得到与终端一致的完整输出（包括 `[LeggedInterface]`、benchmark、错误）。

### 2.5 路径/机器人常量

* `taskFile = config/a1/task.info`（OCS2 参数：Q/R、约束、权重、MPC/SQP 设置、自碰撞、KF 噪声）
* `refFile = config/a1/reference.info`（`defaultJointState`、`comHeight`、目标速度、初始模式）
* `urdfFile = config/assets/a1.urdf`（Pinocchio/OCS2 模型）
* `mjcfFile = config/assets/a1.xml`（MuJoCo 模型）
* `jointNames`：12 个关节顺序必须与 `reference.info`/MJCF/OCS2 状态布局一致（A1: LF, LH, RF, RH 三关节）。

> 新机器人/新场景时，优先把这里硬编码的路径/关节列表替换为 `RobotConfig` 结构体或配置表（见 §4.5、`docs/USAGE_DEVELOPMENT.md` §7.6）。

### 2.6 OCS2 NMPC 组装（重要）

```cpp
auto leggedInterface = std::make_shared<LeggedInterface>(taskFile, urdfFile, refFile);
leggedInterface->setModelFolderCppAd(cppadDir);
leggedInterface->setSqpLogFilePath(sqpLogDir + "/");
leggedInterface->setupOptimalControlProblem(taskFile, urdfFile, refFile, false);
```
* `LeggedInterface` 构造加载模型/设置；`setupOptimalControlProblem` 构造动力学（CppAD 流形）、跟踪代价、
  摩擦锥/零力/零速/法向速度约束、自碰撞软约束、precomputation、rollout、initializer。
* `setModelFolderCppAd` 把 CppAD 生成代码缓存指向 `log/cppad/a1`（避免 /tmp 污染/跨工作目录）。
* `setSqpLogFilePath` 把 SQP 日志指向 `log/sqp/`。

```cpp
auto mpc = std::make_shared<SqpMpc>(leggedInterface->mpcSettings(), leggedInterface->sqpSettings(),
                                    leggedInterface->getOptimalControlProblem(), leggedInterface->getInitializer());
mpc->getSolverPtr()->setReferenceManager(leggedInterface->getReferenceManagerPtr());
auto gaitSchedule = leggedInterface->getSwitchedModelReferenceManagerPtr()->getGaitSchedule();
auto gaitReceiver = std::make_shared<GaitReceiver>(gaitSchedule);
mpc->getSolverPtr()->addSynchronizedModule(gaitReceiver);
TargetTrajectoriesCommand targetCommand(taskFile, refFile);
```
* 求解器：`SqpMpc`（内部 `SqpSolver` + HPIPM）；`setReferenceManager` 必须绑定（替代原 ROS `RosReferenceManager`）。
* `GaitReceiver`：无 ROS 的 `SolverSynchronizedModule`，`setGait(file, name)` 后在下一次 solver 运行前把步态模板插入 `GaitSchedule` 尾部。
* `TargetTrajectoriesCommand`：纯数学转换 `cmd_vel/goal → TargetTrajectories`。
* `CentroidalModelRbdConversions`：`rbdState(36)` ↔ 质心状态 `(24)` 的转换；
  `CentroidalModelPinocchioMapping` / `PinocchioEndEffectorKinematics`：足端运动学/坐标映射。
* `MPC_MRT_Interface`：线程安全策略缓冲；`initRollout(&leggedInterface->getRollout())` 必须先调用。

### 2.7 状态估计、WBC、安全层

```cpp
if (useGroundTruth) { groundTruthEstimate = make_shared<FromGroundTruthEstimate>; stateEstimate = gt; }
else { kalman = make_shared<KalmanFilterEstimate>; kalman->loadSettings(taskFile,false); stateEstimate=kalman; }
auto wbc = make_shared<WeightedWbc>(...); wbc->loadTasksSetting(taskFile, false);
auto safetyChecker = make_shared<SafetyChecker>(centroidalModelInfo);
```
* 选择器（工厂）：`gt` 分支用真值估计器，便于隔离控制器/估计误差；默认 KF 从 `task.info` 的 `kalmanFilter.*` 读噪声。
* 估计器需要同一个 `PinocchioInterface`/`CentroidalModelInfo`/足端运动学引用（注意传值/拷贝语义由构造函数决定）。
* WBC 当前用 `WeightedWbc`；可替换为 `HierarchicalWbc`（已编译）或你自己的 `WbcBase` 子类（见 `docs/LOCOMOTION_CONTROL_TUTORIAL.md` §4）。
* `SafetyChecker::check` 检查 ZYX 姿态是否超过 ±90°（姿态翻转），失败时打印并退出循环。

### 2.8 MuJoCo 平台层与 viewer（位于 `run_sim.cpp`）

```cpp
loadData::loadEigenMatrix(refFile, "defaultJointState", defaultJointAngles);
MujocoSim sim(mjcfFile, jointNames, 0.3208);
sim.reset(defaultJointAngles);
const double dt = sim.timestep(); // 0.002
#ifdef LEGGED_MUJOCO_WITH_VIEWER
std::unique_ptr<MujocoViewer> viewer;
if (useViewer) viewer = make_unique<MujocoViewer>(sim.modelPtr(), sim.dataPtr(), mjcfFile);
#endif
```
* `baseHeight=0.3208` 与 `defaultJointState` 的 A1 站姿匹配；换机器人需重算并更新；
* `dt` 来自 MJCF `model.opt.timestep`；控制循环按 `dt` 运行；
* viewer 相关代码全部包在 `#ifdef LEGGED_MUJOCO_WITH_VIEWER` 中，headless 构建不受影响；无 viewer 时请求 `view` 给出提示；
* `MujocoSim` 是唯一访问 MuJoCo `mjModel/mjData` 的地方（除了 viewer 渲染/锁定）。

### 2.9 传感器预处理与状态估计更新：`run_sim` 的 `makeObservation` + `LeggedControllerCore::updateStateEstimation`

流程（`run_sim.cpp` 先从 `MujocoSim` 填 `Observation`，核心 `LeggedControllerCore` 消费它）：
1. 读 `sim.jointPositions()/jointVelocities()/contacts()/imu()`；
2. 填 `contact_flag_t`（4 项；`MujocoSim::contacts()` 顺序 LF,LH,RF,RH）；
3. `stateEstimate->updateJointStates/updateContact/updateImu`；
4. 若 `gt`：`angVelWorld = imu.orientation * imu.angularVelocity`，`setGroundTruth(orientation, basePosition, angVelWorld, baseLinearVelocity)`；
5. `measuredRbdState = stateEstimate->update(time, period)`；
6. `currentObservation.time += period`；
7. `currentObservation.state = rbdConversions->computeCentroidalStateFromRbdModel(measuredRbdState)`；
8. yaw 连续化：`state(9) = yawLast + shortestAngularDistance(yawLast, newYaw)`（避免 ±π 跳变）；
9. `currentObservation.mode = stateEstimate->getMode()`（由接触腿映射到 OCS2 mode number）。

要点：**时间累加在 `stateEstimate->update` 之后**；`currentObservation` 是算法层和平台层的核心数据交换对象；
新控制器如果需要不同观测预处理，应替换/扩展这个函数（或按 §1 的 `Observation` 模式重构）。

### 2.10 启动阶段（`LeggedControllerCore::reset`，模拟原 `LeggedController::starting`）

```cpp
currentObservation.state.setZero(stateDim);
updateStateEstimation(0.0, dt);
currentObservation.input.setZero(inputDim);
currentObservation.mode = ModeNumber::STANCE;
TargetTrajectories target_trajectories({time},{state},{input});
mpcMrtInterface->setCurrentObservation(currentObservation);
mpcMrtInterface->getReferenceManager().setTargetTrajectories(target_trajectories);
while (!mpcMrtInterface->initialPolicyReceived()) {
  mpcMrtInterface->advanceMpc();
  sleep(1 / mpcDesiredFrequency);
}
if (!gaitName.empty() && gaitName != "stance") gaitReceiver->setGait(gait.info, gaitName, false);
```
* 初始 observation state 清零 → 用当前 sim 真实状态更新 → input 0 → mode STANCE；
* 目标轨迹先用当前状态作为唯一状态（保持姿态/高度），求解器需要至少一个初始策略才能进入实时循环；
* 初始等待在**主线程同步**调用 `advanceMpc()`（MPC 线程还未启动），避免竞争；
* 步态请求在初始策略获得后发出；`GaitReceiver` 在下次 solver 运行前生效。

### 2.11 MPC 后台线程（`LeggedControllerCore` 内，仿真步驱动，重点设计）

```cpp
std::atomic_bool controllerRunning{true};
std::mutex mpcMutex; std::condition_variable mpcCv;
bool mpcRequestPending=false, mpcStop=false;
std::thread mpcThread([&]() {
  for (;;) {
    { unique_lock lock(mpcMutex); mpcCv.wait(lock, [&]{return mpcRequestPending || mpcStop;});
      if (mpcStop && !mpcRequestPending) break;
      mpcRequestPending=false; }
    try { mpcMrtInterface->advanceMpc(); }
    catch (const std::exception& e) { std::cerr << ...; controllerRunning=false; }
  }
});
const double mpcFreq = leggedInterface->mpcSettings().mpcDesiredFrequency_; // 100Hz
const int mpcPeriodSteps = max(1, lround(1.0/(dt*mpcFreq))); // 5
auto requestMpcSolve = [&](){ {lock_guard lock(mpcMutex); mpcRequestPending=true;} mpcCv.notify_one(); };
```
* 方向：`dt=0.002, mpcFreq=100` → 每 5 个控制步请求一次 `advanceMpc()`，即 **100Hz 仿真时间**；
* 为什么不用 `sleep(1/freq)` 墙钟线程？早期墙钟线程在 viewer/软件渲染拖慢主循环时曾导致 MPC 与仿真时钟失步、站立发散；
  改为**按仿真步触发**后，无论渲染/CPU 快慢，MPC 与仿真时间严格同步；同时仍保持 MPC 求解不阻塞 500Hz 主循环（后台线程）；
* `advanceMpc()` 在后台更新 MRT 策略缓冲；主循环通过 `updatePolicy()/evaluatePolicy()` 使用最新策略；
* 异常捕获：MPC 抛异常时置 `controllerRunning=false`，主循环退出；
* 退出：设置 `mpcStop=true`，notify，join 线程（必须做，避免析构时线程仍在访问对象）。

### 2.12 500Hz 主循环逐步解析（`run_sim` 调用 `LeggedControllerCore::update`）

```cpp
for (int step=0; (steps<=0 || step<steps) && controllerRunning; ++step) {
  const double time = step*dt;
  // (a) 墙钟节拍：sleep_until(targetTime)；落后 >50ms 时只 sleep 10us 快速追赶
  updateStateEstimation(time, dt);                                  // (b) 观测预处理+估计
  if (cmdVel 非零) refManager->setTargetTrajectories(cmdVelToTarget(obs)); // (c) 在线目标
  mpcMrtInterface->setCurrentObservation(currentObservation);        // (d) 交给 MPC
  if (step % mpcPeriodSteps == 0) requestMpcSolve();                 // (e) 仿真时间 100Hz 触发
  mpcMrtInterface->updatePolicy();                                   // (f) 取最新策略
  evaluatePolicy(currentObservation.time, currentObservation.state,
                 optimizedState, optimizedInput, plannedMode);      // (g) 策略在 t 处求值
  currentObservation.input = optimizedInput;
  const vector_t x = wbc->update(optimizedState, optimizedInput,
                                 measuredRbdState, plannedMode, dt); // (h) WBC QP
  const vector_t torque = x.tail(actuatedDofNum);                    //    取 tau(12)
  const vector_t posDes = centroidal_model::getJointAngles(optimizedState, info);
  const vector_t velDes = centroidal_model::getJointVelocities(optimizedInput, info);
  if (!safetyChecker->check(...)) break;                             // (i) 安全层
  tauCmd(j) = 3.0*(velDes(j) - jointVel(j)) + torque(j);             // (j) 复刻原版 kp=0,kd=3,ff=tau
  // (k) 平台执行：viewer 时先 lock，setJointTorques+step；
  // (l) viewer 约 60Hz sync() + shouldClose()；
  // (m) 每 250 步打印状态；maxAbsTorque 跟踪；异常/安全时退出
}
```
细节与约定：
* **(a) 节拍**：以 `wallStart + time` 为目标，保证实时仿真；落后太多时的快速追赶避免卡顿后爆发。
* **(c) 目标更新**：用当前观测重算 `cmdVelToTargetTrajectories` 并写入 reference manager（对应原 ROS `TargetTrajectoriesPublisher` 周期刷新指令；`BufferedValue` 线程安全）。
* **(e)(f)(g) 线程交互**：主线程写 observation（内部 try_lock 防阻塞）；MPC 线程拷贝 observation、求解并更新策略缓冲；主线程取策略并在当前状态/时间求值。
* **(j) hybrid 指令语义**：必须与平台层一致：`tau = kp*(posDes - q) + kd*(velDes - dq) + ff`，本工程 kp=0,kd=3,ff=WBC torque（原 `LeggedController` + `LeggedHWSim::writeSim`）。若改平台/真机，在适配层实现同一公式。
* **(k)(l) viewer 锁**：`viewer->lock()` 保护与渲染线程共享的 `mjData`；lock 只包 `setTorques/step`（渲染线程不阻塞主循环太久）；`sync()` 约 16ms 一次，不占用 500Hz 控制预算；窗口关闭后跳出循环。
* **(m) 日志节流**：500Hz 循环只每 250 步（0.5s）打印一次，避免 I/O 拖慢实时性；详细日志走 `log/latest.log`。
* **结束后清理**：停止并 join MPC 线程；析构顺序由栈 RAII 保证（先 viewer，再 sim，再其他对象）。

### 2.13 对照表：`run_sim` 与示例 `run_pd_stand` 的模块对应

| 关注点 | `run_sim.cpp`（完整栈） | `run_pd_stand.cpp`（最小模块化示例） |
|---|---|---|
| 平台层 | `MujocoSim` + 可选 `MujocoViewer` | 相同复用 |
| 算法 | `LeggedControllerCore` 内部：`LeggedInterface/SqpMpc` + `KalmanFilterEstimate` + `WeightedWbc` + `SafetyChecker` + `TargetTrajectoriesCommand/GaitReceiver` | `examples/modular_controller` 的 `JointPdStandController`（独立工程，仅 Eigen） |
| 配置 | `config/a1/{task,reference,gait}.info` | `examples/modular_controller/config/a1/reference.info`（defaultJointState）+ CLI kp/kd |
| 观测预处理 | `run_sim` 的 `makeObservation` → `LeggedControllerCore::updateStateEstimation` | `run_pd_stand` 的 `makeObservation`（字段约定与 `legged_api::Observation` 一致，但独立定义） |
| 输出 | `ControlCommand`（`kp=0,kd=3,ff=WBC torque`）→ app 统一 hybrid 公式 | `ControlCommand.jointTorque`（PD 计算+限幅） |
| 并发 | MPC 后台线程（仿真步 100Hz 触发） | 无后台线程（纯 500Hz 单线程） |
| 日志 | `log/run_sim_*.log` + `log/sqp/` + `log/cppad/` | `examples/modular_controller/log/run_pd_stand_*.log` |
| 安全 | `SafetyChecker` | 简单高度/俯仰守卫 |
| 代码规模 | app 薄壳 ~220 行 + core ~450 行 | 算法库 ~60 行 + app ~230 行 |

**从示例到完整栈的演进已经落地**：`JointPdStandController` ↔ `LeggedControllerCore` 是同一接口模式（`Observation → ControlCommand`）的两个实现；
`run_sim.cpp` 与 `run_pd_stand.cpp` 都是薄壳，只做 `Observation(sensor) -> core.update(obs, dt) -> ControlCommand -> MujocoSim.step()`。
后续新算法既可以整体复制 `examples/modular_controller` 的独立轻量工程，也可以复制 `LeggedControllerCore` 的完整栈模式。

---

## 3. 项目模块边界与架构规范

### 3.1 分层与依赖方向

```
apps/                       组合根/薄壳：CLI、日志、平台↔算法连接、循环、安全/可视化开关
 ├── depends on ──► src/sim (MujocoSim/MujocoViewer: 通用平台)
 ├── depends on ──► src/legged_controller (目标轨迹/步态/安全 + LeggedControllerCore 全栈编排)
 │                       ├──► src/legged_api (Observation/ControlCommand 公共契约)
 │                       ├──► src/legged_interface (OCS2 OCP; coal self-collision)
 │                       ├──► src/legged_estimation (Eigen + Pinocchio KF/GT)
 │                       ├──► src/legged_wbc (qpOASES QP)
 │                       └──► third_party/ocs2 (OCS2 + SQP/HPIPM/BLASFEO)
 └── depends on ──► src/legged_api
third_party/ocs2/*           算法/求解器基础库（OCS2/SQP/HPIPM/BLASFEO、self-collision/coal、pinocchio 接口）
third_party/install|src      第三方依赖（基础设施，算法开发不改）
examples/solvers/            各库直接可运行示例（Eigen/BLASFEO/HPIPM/qpOASES/Pinocchio/coal）
examples/modular_controller/ 独立参考工程（自带 CMake/契约/平台层拷贝/配置；不依赖根 src/、apps/）
```
**禁止反向依赖**：算法库不得 include `sim`/GLFW/MuJoCo/应用层；`sim` 不 include OCS2/Eigen 算法模块（除 Eigen 基础类型）；
`legged_estimation` 不依赖 `legged_wbc` 等。CMake 用 `PUBLIC/PRIVATE` 明确接口边界。

### 3.2 现有模块职责清单

| 模块 | 职责 | 输入 → 输出 | 修改频率 |
|---|---|---|---|
| `legged_api` | 公共数据契约（平台无关） | `Observation`（含可选真值）/`ControlCommand` | 低 |
| `sim` | MuJoCo 读写/接触/IMU/Viewer | 关节力矩/模型文件 → 状态/IMU/接触；`mjData` 步进 | 低（换机器人/换仿真器才改） |
| `legged_interface` | OCP 建模（代价/约束/参考/初始化） | task/ref/urdf → `OptimalControlProblem`/settings/gait/reference | 中高（改控制问题/参数） |
| `legged_wbc` | 全身控制 QP（加权/分层） | desired state/input + measured rbd → 42维解 → tau | 中（改任务/权重/QP） |
| `legged_estimation` | 状态估计（KF/真值） | q/dq/IMU/contacts → `rbdState` | 中（改估计器/噪声） |
| `legged_controller` | 目标轨迹/步态/安全 + **`LeggedControllerCore` 全栈算法编排** | `Observation` + cmdVel/gait → `ControlCommand`；内部 MPC 线程 | 中（扩展/换算法） |
| `examples/modular_controller` | 独立最小模块化控制器参考工程（PD 站立） | `Observation` → `ControlCommand` | 模板参考/新算法起点 |
| `apps/` | 组合根/运行入口 | CLI/config → 完成一次运行 | 高（新实验/新入口） |
| `examples/solvers` | 求解器/线性代数学习 demo | 固定小问题 → 结果打印 | 低 |

### 3.3 数据/时序标准约定

| 约定 | 标准 |
|---|---|
| 控制周期 | 由 `MujocoSim::timestep()` 得出（默认 0.002s = 500Hz）；不要硬编码循环中的 dt |
| MPC 触发 | 按**仿真步**每 `round(1/(dt*mpcDesiredFrequency))` 步触发后台线程 `advanceMpc()`（不要用墙钟 sleep），保证可视化/负载变化不破坏同步 |
| 观测时间 | `currentObservation.time` 随仿真步累加；日志/策略求值用该仿真时间 |
| 关节顺序 | 全栈统一 `LF_HAA/HFE/KFE, LH_..., RF_..., RH_...`；新机器人改一处必须同步全部（config/URDF/MJCF/app） |
| 四元数 | Eigen/MuJoCo `(w,x,y,z)`；ROS 消息 `(x,y,z,w)` 适配层转换 |
| 姿态 | 状态用 ZYX 欧拉角；yaw 必须连续化（`shortestAngularDistance`） |
| 接触顺序 | `LF,LH,RF,RH`；`contacts=1111` 表示全接触；`ModeSchedule` 的名称来自 `gait.info` |
| 力矩指令 | `hybrid tau = kp*(posDes - q) + kd*(velDes - dq) + ff`；当前 `run_sim` 用 `kp=0,kd=3,ff=WBC tau`；`run_pd_stand` 直接发 PD 力矩 |
| 日志 | 一律写 `log/<app>_<timestamp>.log` + `latest.log`；OCS2 SQP 写 `log/sqp/`；CppAD 缓存 `log/cppad/a1`；终端只输出路径 |
| 构建 | CMake 顶层已统一 `third_party/install` 前缀 + `-Wl,--disable-new-dtags`；新模块用普通 CMake target，不引入 ROS/catkin/ament |
| 环境 | 先 `source scripts/env.sh`；禁止在代码/配置硬编码本机 `/opt/openrobots` 路径 |

### 3.4 全库模块覆盖矩阵（无遗漏核对）

| 库 | 模块化封装/调用位置 | 在运行链路中的实际使用 | 直接示例/源码参考 |
|---|---|---|---|
| **Eigen** | `legged_api` 类型 + 所有算法库；`LinearKalmanFilter`/`WbcBase`/`JointPdStandController`/`LeggedControllerCore` | KF 协方差/矩阵运算、WBC 任务矩阵/Hessian、状态转换、PD 控制 | `examples/solvers/demo_eigen.cpp`；`third_party/src/eigen/doc/examples/` |
| **Pinocchio** | `ocs2_pinocchio_interface` + `legged_wbc`/`legged_estimation`/`legged_interface` | `LeggedInterface` 建模型；WBC `forwardKinematics/computeJointJacobians/getFrameJacobian/CRBA/RNEA/centroidal`；KF 足端运动学 | `examples/solvers/demo_pinocchio.cpp`；`third_party/src/pinocchio/examples/` |
| **coal (hpp-fcl)** | `third_party/ocs2/ocs2_self_collision`（`PinocchioGeometryInterface`） | `LeggedInterface::getSelfCollisionConstraint` 使用 `task.info selfCollision` 的 8 对 link pairs 权重软约束（OCS2 SQP 求解中生效） | `examples/solvers/demo_self_collision.cpp` |
| **OCS2** | `src/legged_interface`（OCP）+ `LeggedControllerCore`（`SqpMpc`/`MPC_MRT_Interface`/`ReferenceManager`）+ `legged_controller` 的 `TargetTrajectoriesCommand`/`GaitReceiver` | NMPC 优化（代价/约束/动力学/CppAD）、步态与目标轨迹、MRT 后台线程；`SqpSolver` 输出 `log/sqp/` | `third_party/ocs2/ocs2_legged_robot/src/`、各 `test/`、`docs/SOLVER_FOUNDATIONS.md` |
| **qpOASES** | `src/legged_wbc`（`WeightedWbc` / `HoQp` / `HierarchicalWbc`，PRIVATE 依赖） | `LeggedControllerCore::update` 每 500Hz 调 `wbc->update()` 解 42 维 WBC QP | `examples/solvers/demo_qpoases.cpp`、`demo_compare.cpp`；`src/legged_wbc/src/{WeightedWbc,HoQp}.cpp` |
| **HPIPM** | `third_party/ocs2/ocs2_sqp/hpipm_colcon/src/HpipmInterface.cpp` -> `ocs2_sqp/SqpSolver` | 每个 SQP 迭代解一次 OCP-QP（`d_ocp_qp` 数据结构），由 `LeggedControllerCore` 的 MPC 线程触发 | `examples/solvers/demo_hpipm_dense.cpp`、`demo_hpipm_ocp.cpp`、`demo_compare.cpp`；`third_party/src/hpipm/test_problems/` |
| **BLASFEO** | `blasfeo_colcon` 构建/链接为 HPIPM 线性代数后端（`libblasfeo`），并暴露 direct API 示例 | OCS2 SQP→HPIPM 的稠密小矩阵分解/乘加；`run_sim`/`demo_*` 均链接 `libblasfeo` | `examples/solvers/demo_blasfeo.cpp`；`third_party/src/blasfeo/examples/` |
| **MuJoCo** | `src/sim`（`MujocoSim` + `MujocoViewer`） | 物理仿真/传感器/接触/原生 simulate UI；平台薄壳 `run_sim.cpp`/`run_pd_stand.cpp` 调用 | `third_party/src/mujoco/sample/`；`docs/USAGE_DEVELOPMENT.md` |

**快速自检命令**（确认所有库均在主工程链路中生效）：

```bash
# 查看 src 中对各库/模块的显式调用
grep -RIn "ocs2_\|qpOASES\|blasfeo\|hpipm\|coal\|pinocchio\|Eigen" src examples | head -40
# 查看 run_sim 动态链接的库（Eigen 为 header-only）
ldd build/apps/run_sim | grep -E "ocs2|qpOASES|blasfeo|hpipm|pinocchio|coal|mujoco|glfw"
# 直接运行各库参考 demo
for d in demo_eigen demo_blasfeo demo_qpoases demo_hpipm_dense demo_hpipm_ocp \
         demo_compare demo_pinocchio demo_self_collision; do
  echo "=== $d ==="; ./build/examples/$d | head -5
done
```
已有验证基线：`run_sim` 站立/trot（`gt`/KF）、`run_sim ... hier`（`HierarchicalWbc`，走 `HoQp`+qpOASES 分层路径）、
`run_pd_stand` 站立、`demo_*` 全部运行通过。

---

## 4. 标准模块化开发流程（SOP）

把“需求 → 可运行、可验证、可提交”的流程标准化。每一步都有输入/输出/检查点。

### 阶段 0：需求与验收标准（先写清楚）
- 功能目标（控制器/约束/步态/机器人/接口…）；
- 输入输出数据契约（用 `Observation`/`ControlCommand`/OCS2 types 描述，标明维度/顺序/坐标系）；
- 复用边界（哪些复用 `sim`/现有模型/配置，哪些要改）；
- 验收指标（例：站立 5s base_z、姿态误差、接触序列、轨迹 tracking 误差、最大力矩、SQP/WBC 耗时上限、日志无 ERROR）。
- 产出：一段项目 issue/README 小节或文档草稿；**没有验收标准的任务不要开工**。

### 阶段 1：选择模块层级与依赖方向
按任务类型决策（见 §5 配方表）：
- 新独立控制律/策略（PD/CPG/RL/自定义 MPC）→ 复制整个 `examples/modular_controller` 为 `examples/<your_project>`（独立 CMake 工程，纯算法库 + 薄壳 app；不要放进根工程 `src/`）；
- 改现有 NMPC 问题 → 改 `legged_interface`（OCP/约束/代价/reference/gait）；
- 改 WBC → 新增 `WbcBase` 子类或改任务权重（`legged_wbc`）；
- 改估计器 → 新 `StateEstimateBase` 子类（`legged_estimation`）；
- 换机器人/平台 → 改 `config/assets` + `config/<robot>` + `sim` 配置；算法库不动。
依赖检查：新模块是否只依赖 A/B 类必要的库？是否误引入 `sim`/MuJoCo/GLFW？CMake 中是否最小链接？

### 阶段 2：建立模块骨架与公共契约
按模板创建目录：
```
src/<module>/
├── CMakeLists.txt                 # 只暴露 PUBLIC include；依赖最小化
├── include/<module>/Observation.h / ControlCommand.h / <Controller>.h
└── src/<Controller>.cpp
```
* 先冻结 `Observation`/`ControlCommand`/`Config` 字段与单位/顺序（注释+构造断言/尺寸检查）；
* 实现 `reset(observation)` 与 `update(observation, dt)`（或 WBC/估计器接口）；
* 不写任何打印/文件/阻塞/平台调用（日志在 app 层；算法错误用异常/返回状态）；
* 加 `apps/test_<module>.cpp` 写最小单元测试（无 gtest 风格参考 `apps/test_hoqp.cpp`；测试关键方程/限幅/边界/维度错误）。

### 阶段 3：算法实现与离线验证
* 用小而确定的单元测试验证：零误差/零速度/饱和限幅/异常输入；
* 有解析解/小规模对照时，写等价参考实现（Eigen 或 `examples/solvers` demo 风格）比对；
* 参数放 Config 结构体（默认合理、可被配置文件/CLI 覆盖）；不写魔法数；
* 对涉及 OCS2 的改动：CppAD 改动后删除 `log/cppad/a1` 或设置 `recompileLibrariesCppAd true`，先 headless 跑通；
* 检查边界：NaN/Inf 输入、零除、维度 mismatch、约束冲突、状态复位。

### 阶段 4：配置/模型复用（不要重复造轮子）
* 机器人默认姿态/高度/目标速度/步态/权重：复用 `config/a1/{task,reference,gait}.info`；新参数加入已有 `.info`（用 OCS2 `loadData` 读取）或独立 CLII 参数；
* 机器人本体/惯量/关节限位/摩擦/接触：改 `config/assets/<robot>.{urdf,xml}`（`tools/urdf2mjcf.py`），不要在控制循环里硬编码；
* 新机器人：按 `docs/USAGE_DEVELOPMENT.md` §7.6 更新 URDF/MJCF、`defaultJointState`、`baseHeight`、`jointNames`、`contactNames3DoF`、`MujocoSim` 足端前缀与 `torqueLimitsTask`；
* 保证 `defaultJointState` 与 MJCF 初始 base 高度匹配（A1 0.3208），`kalmanFilter.footRadius` 与足球半径一致（0.02）。

### 阶段 5：集成到薄壳应用
复制 `examples/modular_controller/`（轻量独立工程）或 `apps/run_sim.cpp`（完整栈，逻辑委托给 `LeggedControllerCore`）的薄壳骨架，按顺序实现：
1. CLI/配置文件解析 + 帮助信息；
2. 日志初始化（`log/<app>_<timestamp>.log` + `latest.log`，`dup2` 捕获 stdout/stderr）；
3. 平台初始化（`MujocoSim` 加载模型/reset；可选 `MujocoViewer` 带 `#ifdef` 保护）；
4. 配置读取 → 算法模块构造 → `reset(initialObservation)`；
5. 循环：节拍控制 → 传感器预处理 → `update` → 输出限幅/安全 → 平台执行（viewer 锁）→ 60Hz `viewer->sync()` → 节流日志；
6. 后台线程（若有）：与主循环共享数据用 mutex/condition_variable/atomic，退出置停止标志并 `join`；
7. 退出清理：按 RAII 顺序析构 viewer/sim/线程；无泄漏/悬空引用；
8. 独立示例在 `examples/modular_controller/CMakeLists.txt` 添加目标（根工程 app 在 `apps/CMakeLists.txt`），链接最小集合（算法库 + 平台库 + 真正需要的库）；
9. 编译选项沿用项目风格（C++17；OCS2/算法库如需要可加 `${OCS2_CXX_FLAGS}/${OCS2_PINOCCHIO_FLAGS}`）。

### 阶段 6：调试与验证工作流（标准顺序）
1. **编译**：`source scripts/env.sh; cmake --build build -j4 --target <app>`；
2. **headless + 最简模式**（新控制器先单测/小步数；完整栈先 `gt`）：
   `./examples/modular_controller/build/run_pd_stand 500` / `./build/apps/run_sim 1000 trot 0.3 0 0 gt`；
3. 看 `log/latest.log`：确认无 ERROR/Safety/异常；检查输出指标与验收标准；
4. 打开**原生 viewer**：`... view`（WSL2 由 `scripts/env.sh` 自动软渲染）；看姿态/接触/步态/抖动；
5. **KF 模式**（完整栈去掉 `gt`）验证估计器：比较 `est_pos` 与真值；必要时调 `task.info` 噪声；
6. **性能检查**：完整栈看 SQP benchmark（平均 LQ/QP/Linesearch 总耗时 < 1000/mpcFreq ms，留余量）；WBC 在 500Hz 预算内；
7. **回归**：跑 §6 标准回归命令；修改前基线/修改后对比（height/attitude/contacts/distance/max|tau|/耗时）；
8. **边界**：极端指令/时长/关闭窗口/异常输入/日志路径；确认日志/资源清理正常。

### 阶段 7：重构/模块化审查
* app 中是否出现应归算法库的逻辑（控制器方程/状态估计/约束计算）？→ 迁入对应模块；
* 算法库是否直接访问 MuJoCo/文件/stdio？→ 改为参数/接口传入；
* 是否有复制粘贴的循环/日志/ viewer 代码？→ 抽公共函数/模板（如 `run_sim`/`run_pd_stand` 的日志/viewer 模式可提取为 `apps` 辅助头文件；日志逻辑保持统一）；
* 是否有硬编码机器人参数/路径？→ 集中配置；
* 线程共享数据是否都有同步/生命周期保证？→ 检查 mutex/atomic/join；
* 是否引入了不必要依赖（如算法库链接 sim/GLFW/OCS2）？→ 删掉；
* CMake/cache/CppAD 路径是否遵循 workspace 规则？→ 保持 `log/`、`third_party/install`。

### 阶段 8：文档、测试与提交
* 更新 `README.md`/`docs/*`（新模块入口、运行命令、配置键、验收结果）；
* 保持 `third_party` 源码/依赖不被随意修改；若必须改，记录到 `docs/MIGRATION.md` 补丁表；
* `git status` 检查没有 `build/`/`log/`/临时文件/big binary；`.gitignore` 已覆盖；
* 提交信息清晰（中文/英文均可，说明模块、接口、配置、验证命令）；如推送 GitHub 先确保凭据不写入 repo/remote URL。
* 完成定义（DoD）：代码可编译 + 单元测试/回归通过 + headless/viewer 验证 + 日志干净 + 文档更新 + 无无关改动。

---

## 5. 常见工程任务配方（照着改）

| 任务 | 主要改动位置 | 配置 | 验证 |
|---|---|---|---|
| 全新独立控制律（PD/CPG/RL/自写 MPC） | 复制 `examples/modular_controller` 为 `examples/<name>`（独立工程） | 自带 `Config` 结构/文件 | 独立构建 + 单测 + `run_<name> 1500 view` |
| 改站立高度/速度/步态 | `config/a1/{reference,gait}.info` | `comHeight`、`defaultJointState`、`gait.info` 模板、`swing_trajectory_config` | `run_sim 1000 trot 0.3 0 0 gt` 日志/窗口 |
| 改 NMPC 权重/约束参数 | `config/a1/task.info`（`Q/R`、torque/friction/weight/selfCollision） | 直接改 `.info` | 对比接触/base/benchmark |
| 加新代价/约束（OCS2） | `src/legged_interface/.../LeggedInterface.cpp`（`setupOptimalControlProblem`）+ 新类（继承 `StateInputCost`/`StateInputConstraint`） | `task.info` 加参数；注意 CppAD 缓存 `log/cppad/a1`（删掉重编或 `recompileLibrariesCppAd=true`） | headless `gt` 先验证 |
| 改 WBC 任务/权重/分层 | `src/legged_wbc/{include,src}`（`WbcBase::formulate*Task`/`WeightedWbc`/`HierarchicalWbc`/`HoQp`） | `task.info` 的 `weight`/`swingLegTask`/`torqueLimitsTask` | `test_hoqp` + `run_sim ... gt` + 对比 max|tau|/姿态 |
| 改状态估计器 | `src/legged_estimation/*`（继承 `StateEstimateBase`）或 `run_sim` 选择分支 | `task.info` `kalmanFilter.*` | `gt` vs KF 对比 `est_pos`/姿态 |
| 改机器人 | `config/assets/<robot>.{urdf,xml}`、`config/<robot>/*.info`（独立示例用 `examples/modular_controller/config/`）、app/sim 中关节名与足端前缀 | `defaultJointState`、`baseHeight`、`contactNames3DoF`、`torqueLimitsTask` | `run_sim 2500`、独立示例 `run_pd_stand` 站立回归 |
| 接真实传感器/真机 | 替换 app 里的 `makeObservation`/`updateStateEstimation` 与执行层（新 HardwareInterface），算法库不动 | 硬件配置 | 先硬件在环/安全限幅/急停 |
| 新步态 | `config/a1/gait.info` + `GaitReceiver::setGait` / `SwingTrajectoryPlanner` | gait 模板 | `run_sim 1500 <gait> ...` 看接触序列 |
| 新日志/分析 | app 日志重定向/每 N 步输出；分析 `log/latest.log`/`log/sqp/*` | — | 确认日志在 `log/` |
| 求解器/数学算法实验 | `examples/solvers/demo_*.cpp` 或新 `apps/test_*.cpp` | — | `./build/examples/demo_*` / 自写 test |
| 原生可视化/录制 | `src/sim/MujocoViewer.*` 封装（保持 passive 模式） | `view` 开关 | `view` 窗口 + 日志一致性 |

---

## 6. 标准回归与验收命令

每次改动后至少运行（先 `source scripts/env.sh`）：

```bash
# 1) 构建（根工程算法/app）
cmake --build build -j4
# 1b) 独立示例工程（examples/modular_controller）
cmake -S examples/modular_controller -B examples/modular_controller/build
cmake --build examples/modular_controller/build -j4

# 2) 单元测试/演示
./build/apps/test_hoqp
./build/examples/demo_compare
./build/examples/demo_hpipm_ocp
./build/examples/demo_pinocchio
./build/examples/demo_self_collision

# 3) 独立模块化示例（PD 站立 3s）
./examples/modular_controller/build/run_pd_stand 1500

# 4) 完整栈 headless 回归
./build/apps/run_sim 2500                       # 站立 5s
./build/apps/run_sim 3000 trot 0.3 0 0 gt        # GT 估计器下 trot
./build/apps/run_sim 1500 trot 0 0 0             # KF 原地 trot
./build/apps/run_sim 1500 hier                   # HierarchicalWbc 路径（HoQp/qpOASES）

# 5) 可视化（WSL2 由 env.sh 自动软渲染）
./examples/modular_controller/build/run_pd_stand 1500 view
./build/apps/run_sim 3000 trot 0.3 0 0 view
```
验收参考：独立示例 `run_pd_stand` 站立 base_z≈0.31m、接触 1111；`run_sim` 站立 base_z≈0.33m、四足 1111、SQP 平均 <10ms/次；
`run_sim trot 0.3` 5.5s 约前进 1.5m、姿态稳定；日志无 `ERROR`/`Safety check failed`。

---

## 7. 常见失败模式与定位路径

| 现象 | 首先看/改 |
|---|---|
| 编译找不到头文件/库 | 是否 `source scripts/env.sh`；算法库是否链接了错误目标；CMake 是否 `find_package` vendored 前缀 |
| 算法模块运行异常/维度错误 | 单测 `Observation` 尺寸/关节顺序；输入 NaN/极端值；`Config` 限幅 |
| 站立塌陷/发散 | `defaultJointState` vs MJCF baseHeight；kp/kd/dt；`torqueLimit`/`ctrlrange`；摩擦；先 headless 再 viewer；完整栈先 `gt` |
| MPC 策略不更新/滞后 | 检查 `mpcPeriodSteps`、`requestMpcSolve`、`advanceMpc` 线程是否异常/退出；查看 `log/latest.log` 中 MPC error；预算是否超过 10ms |
| Viewer 卡顿/退出异常 | 是否 `source scripts/env.sh`（WSL 软渲染）；锁范围是否只包 step；是否在 headless 构建中请求 view |
| 日志没有内容/写到别处 | 根工程在 `log/`；独立示例在 `examples/modular_controller/log/`；启动后终端只打印路径；`latest.log` 指向当前 run |
| CppAD 报错/用了旧模型 | 删 `log/cppad/a1` 或设 `recompileLibrariesCppAd true`；检查 modelFolderCppAd 覆盖逻辑 |
| 新机器人走路/站立异常 | 检查 URDF/MJCF 关节限位/inertia/torque、jointNames 顺序、contact 名字、足端碰撞 geom 前缀、`reference.info` 参数 |

---

## 8. 结语：标准参考的最小公式

> **一个模块 = 清晰的输入/输出契约 + 独立可测的算法库 + 最小编译依赖；**（独立示例不混入根 `src/`）
> **一个应用 = 配置/日志/平台/算法组装 + 确定性时序 + 安全/退出；**
> **一个改动 = 验收标准 + headless/GT 基线 + viewer/回归验证 + 文档/提交。**

先整体复制 §1 的独立工程 `examples/modular_controller` 来开发自己的新控制器，跑通“观测→控制器→力矩→仿真→日志/窗口”闭环；再按 §4 接入 OCS2/WBC/KF（或直接扩展为新栈），即可在不破坏现有 `run_sim` 参考实现的前提下持续演进。
