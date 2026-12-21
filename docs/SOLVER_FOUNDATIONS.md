# 求解器与优化计算基础专题：Eigen / BLASFEO / HPIPM / qpOASES

> 配套可运行 demo：`examples/solvers/demo_{eigen,blasfeo,qpoases,hpipm_dense,hpipm_ocp,compare}.cpp`
> 前置阅读：`docs/LOCOMOTION_CONTROL_TUTORIAL.md`（运控算法开发实践教程）、`third_party/README.md`（库分层）。
> 本文目标：补齐“运控/求解器底层”的数学与 API 基础，但不陷入工程实现细节；明确每个库在
> `legged_control → OCS2/WBC → MuJoCo` 栈中的位置，学会读懂、会用、能排错。

---

## 0. 全局地图：四个库分别在什么位置？

```
                    ┌──────────────────────────────────────────────────────┐
运控建模层            │ OCS2: OptimalControlProblem (cost / constraint / AD) │  ← 你的算法主要工作
(OCS2 / legged_*)   │        └── SQP solver: 每个 iteration 解一个结构化 QP   │
                    └───────────────────────┬──────────────────────────────┘
                                            │ 线性化后的 QP: x_{k+1}=A x_k + B u_k
                                            ▼
QP 求解层            ┌───────────────────────┴──────────────────────────────┐
                    │ HPIPM: dense QP / OCP QP（内点法 IPM，Riccati/condensing）│  ← SQP 的 QP 子问题
                    │ qpOASES: 在线主动集法 QP（WeightedWbc / HoQp）          │  ← WBC 的 QP
                    └───────────────────────┬──────────────────────────────┘
                                            │ 稠密小规模线性代数内核 (BLAS/LAPACK)
                                            ▼
线性代数层            ┌───────────────────────┴──────────────────────────────┐
                    │ BLASFEO: 面向嵌入式优化的 packed 小矩阵 BLAS/LAPACK      │  ← HPIPM/OCS2 底层
                    │ Eigen: C++ 模板矩阵库，高层组装/分解/求解                 │  ← OCS2 类型、WBC 任务矩阵组装
                    └──────────────────────────────────────────────────────┘
```

| 库 | 定位（一句话） | 本工程里被谁使用 | 你需要的掌握程度 |
|---|---|---|---|
| **Eigen** | C++ 高层线性代数（矩阵/向量/分解/求解） | OCS2 `Types.h` (`vector_t/matrix_t`)、`legged_interface`、`legged_wbc`、`legged_estimation`、所有任务/约束/权重矩阵组装 | 会常用分解和写法、能看懂 KKT/任务矩阵代码 |
| **BLASFEO** | 面向最优控制/嵌入式的小中等规模稠密矩阵高性能 BLAS/LAPACK（packed panel-major + SIMD kernel） | HPIPM 内部稠密线性代数；OCS2 的 `blasfeo_colcon`/`hpipm_colcon` 封装 | 理解 packed 格式/API 风格/CPU 特性；一般不用它写业务代码 |
| **HPIPM** | 高性能内点法 QP 求解器，支持 dense QP 与树/OCP 结构化 QP（MPC/轨迹优化） | OCS2 `ocs2_sqp` 的 QP 子问题（`hpipm_colcon` 封装，见 `HpipmInterface.cpp`）；`ocs2_ipm` | 理解 QP/OCP-QP 数据组织、内点法流程、状态/迭代/容差/热启动；会读日志 |
| **qpOASES** | 在线主动集法（online active set）QP 求解器，擅长小规模实时 QP 与热启动 | `src/legged_wbc/src/WeightedWbc.cpp`、`HoQp.cpp`（PRIVATE 依赖） | 会建模标准 QP、调用 `QProblem/QProblemB`、热启动、读主动集/对偶/迭代数 |

---

## 1. 线性代数与矩阵分解基础

### 1.1 为什么优化控制离不开这些分解

一个 QP 或 KKT 系统最终都要落到线性方程/最小二乘求解：

* 无约束二次型 `min 1/2 x^T H x + g^T x` → `H x = -g`（H 对称正定时用 Cholesky `x = H^{-1}(-g)`）；
* 等式约束 QP → KKT 鞍点系统（对称不定）；
* 最小二乘/约束投影/伪逆 → QR、SVD；
* 内点法（HPIPM）每步 Newton 迭代 → 结构化的 KKT 系统，利用 Riccati 递推/分解求解；
* 主动集法（qpOASES）→ 从工作集中剔除/加入约束后反复解约化线性系统（更新 Cholesky 因子）。

### 1.2 常用分解速查

| 分解 | 适用矩阵 | 作用 | 复杂度 | 数值特性/建议 | Eigen API |
|---|---|---|---|---|---|
| Cholesky LLT | 对称正定 (SPD) | `A = L L^T`，解线性方程组/二次型 | ~n³/3 | 最快、最省内存；只适用于 SPD（KKT 系统不适用） | `A.llt()` |
| LDLT | 对称（可不定） | `A = P^T L D L^T P`（带主元） | ~n³/3 | 对称不定系统首选（KKT/鞍点） | `A.ldlt()` |
| LU (部分主元) | 一般方阵 | `P A = L U`，解方阵方程组 | ~2n³/3 | 通用，注意条件数/主元 | `A.partialPivLu()` |
| QR | 一般/超定/欠定 | 最小二乘、正交化、零空间 | ~2mn² - ... | 稳定；列主元 QR 可做秩揭示最小二乘 | `colPivHouseholderQr()` |
| SVD | 任意矩阵 | 伪逆、秩、条件数、最小二乘、核/正交补 | 较贵 ~O(mn²) | 最稳健；用于离线/诊断或秩亏问题 | `jacobiSvd()`/`bdcSvd()` |
| 特征分解 | 对称矩阵 | 正定性检查、条件数、二次型主轴 | `O(n³)` | 对称用 `SelfAdjointEigenSolver` | `SelfAdjointEigenSolver` |

**条件数**：`cond(A) = σ_max / σ_min`（对称正定即 `λ_max/λ_min`）。它直接决定线性求解的相对误差上界
（`||Δx||/||x|| ≤ cond(A) ||Δb||/||b||`）。在 MPC/WBC 中，权重尺度差异（例如力矩限幅 vs 状态误差）会造成
KKT 矩阵条件数变差，表现为求解器发散、QP infeasible 或偶发数值噪声；对策：合理缩放权重/变量、加正则化
（`H + εI`，Levenberg-Marquardt 式）、检查约束线性相关。

### 1.3 等式约束 QP 与 KKT 系统

问题：
```
min_x  1/2 x^T H x + g^T x    s.t.  A x = d
```
拉格朗日函数 `L = 1/2 x^T H x + g^T x + λ^T (A x - d)`，一阶必要条件：
```
H x + g + A^T λ = 0
A x - d         = 0
```
即鞍点线性系统：
```
[ H   A^T ] [ x ]   [ -g ]
[ A    0  ] [ λ ] = [  d ]
```
KKT 矩阵是对称不定的（H 正定时有 n 个正特征值、m 个负特征值），因此 **不要用 LLT**，用 LDLT（带主元）或
partialPivLu 求解；或者在约束数少的场合用**零空间法**：

1. 求特解 `x0` 满足 `A x0 = d`（如 `A.completeOrthogonalDecomposition().solve(d)`）；
2. 求 `A` 的零空间基 `Z`（`FullPivLU<MatrixXd>(A).kernel()`），任何可行解 `x = x0 + Z y`；
3. 代入目标得无约束约化 QP：`min_y 1/2 y^T (Z^T H Z) y + (Z^T(H x0 + g))^T y`，SPD 用 LLT/LDLT；
4. `x = x0 + Z y`，拉格朗日乘子可由 `A^T λ = -(H x + g)` 恢复。

**和 legged_wbc 的联系**：`src/legged_wbc/src/HoQp.cpp` 的分层 QP 就是“在高层任务等式约束的零空间里解低层任务”，
本质是上述零空间法的迭代/矩阵版；`WeightedWbc.cpp` 则是把多个任务加权合并成一个标准 QP
`min 1/2 z^T (A_w^T A_w) z + ...`（最小二乘形式）。见 §3.3。

### 1.4 Demo 1：`examples/solvers/demo_eigen.cpp`

```bash
source scripts/env.sh
cmake --build build -j4 --target demo_eigen
./build/examples/demo_eigen
```
内容：
1. 随机生成 SPD 矩阵 `H = M^T M + 3I`，分别用 LLT/LDLT/LU/QR/SVD 解 `H x = b`，打印残差与相互差异
   （预期 ~`1e-16` 量级），并用 `SelfAdjointEigenSolver` 打印最小/最大特征值与条件数；
2. 随机等式约束 QP 4 变量 2 约束，构造 KKT 矩阵用 `LDLT` 解，检查 `|KKT sol - rhs|`、`|A x-d|`、
   平稳性 `|H x + g + A^T λ|`；再用零空间法求同一问题，比较两种解差（~`1e-16`）；
3. `3x2` 超定最小二乘用 SVD 求解。

---

## 2. 优化计算与 QP 求解器基础

### 2.1 标准 QP 形式与 KKT 条件

qpOASES / HPIPM 的 dense QP 都处理如下标准形式：

```
min_x  1/2 x^T H x + g^T x
s.t.   lb  ≤ x  ≤ ub            (变量界 / box constraints)
       lbA ≤ A x ≤ ubA          (线性不等式/等式约束；lbA=ubA 即等式)
       可选：slack 变量处理软约束（HPIPM 的 ns/soft constraints）
```
其中 `H` 对称半正定/正定。KKT 条件（记 `λ` 为等式/约束乘子，`z_l,z_u` 为界乘子）：
```
H x + g + A^T λ - z_l + z_u = 0
A x = b (或不等式)
z_l ⊙ (x - lb) = 0,  z_u ⊙ (ub - x) = 0,  z_l,z_u ≥ 0   （互补松弛）
```
两个主流求解路线：
* **主动集法（qpOASES）**：猜一组“活跃约束”（工作集），把活跃约束当等式，解约化 KKT/Cholesky；
  若不满足对偶/可行性则按对偶符号交换一个活跃约束，重复直到 KKT 满足。优势：每次迭代工作量小、
  热启动快（给出上次的 active set，下一控制周期只需很少甚至 0 次迭代）；劣势：最坏迭代数不确定。
* **内点法（HPIPM）**：用障碍函数 `-μ Σ log(s_i)` 处理不等式 → 每个 μ 解一个等式约束的 Newton 系统
  （结构化的 KKT），逐步减小 μ 到收敛。优势：迭代数稳定（一般个位数~十几次）、适合结构化大规模；
  劣势：热启动不如主动集直接、需要更多内存/线性代数。

数值上要检查：原始残差/对偶残差/互补松弛/迭代数/求解状态；QP infeasible 或达到最大迭代数时，
看约束是否矛盾/线性相关/尺度是否过大。

### 2.2 qpOASES：在线主动集 QP（WBC 使用的求解器）

**源码示例（本地）**：`third_party/src/qpOASES/examples/`
* `example1.cpp`：`QProblem` 标准 QP（bounds + `lbA/ubA`）冷启动 + `hotstart`；
* `example1b.cpp`：`QProblemB` 只有变量界（无一般线性约束）；
* `example2.cpp`/`example3*.cpp`：equality/constraint 变体；
* `qrecipe.cpp`/`qrecipeSchur.cpp`：稀疏大问题与 Schur 补；`exampleLP.cpp`：LP；`example4*.cpp`：高级选项。

关键 API 模板（`demo_qpoases.cpp`，也是 `WeightedWbc.cpp` 的用法）：
```cpp
#include <qpOASES.hpp>
using namespace qpOASES;
real_t H[4] = {4,1,1,2};      // 稠密矩阵按列主序（对称矩阵顺序无关）
real_t g[2] = {1,1}, A[2] = {1,1};
real_t lb[2]={-1,-1}, ub[2]={1.5,0.5}, lbA[1]={1}, ubA[1]={1};
QProblem qp(2, 1);             // nv, nc
Options opt; opt.printLevel=PL_LOW; opt.enableEqualities=BT_TRUE; qp.setOptions(opt);
int_t nWSR = 20;
qp.init(H, g, A, lb, ub, lbA, ubA, nWSR);     // 返回后 nWSR 为实际迭代数
real_t x[2], y[2+1]; qp.getPrimalSolution(x); qp.getDualSolution(y);
real_t obj = qp.getObjVal();
qp.hotstart(g_new, lb_new, ub_new, lbA_new, ubA_new, nWSR);  // 热启动
```
要点：
* `nWSR` 初值必须给足够大（WBC 中设 `20`；大规模问题可增大）；返回后为实际迭代次数；
* Dense 矩阵按**列主序**传递；`H` 必须对称正半定（或正定）；维度 `QProblem(nv, nA)` 构造时固定；
* `getDualSolution` 顺序：`[dual bounds (nv), dual constraints (nc)]`（explain sign conventions；对偶解不一定唯一）；
* `Options` 可设 `printLevel`（`PL_NONE` 静默，WBC 用 `PL_LOW`）、`enableEqualities`（启用等式约束处理）、
  `numRefinementSteps` 等；对实时 WBC，热启动能极大减少迭代；
* 内部 QP：`WeightedWbc::update` 用 `H = A_w^T A_w`、`g = -A_w^T b_w` 把加权任务转成标准 QP，
  约束 `A << constraints.a_, constraints.d_`、`lbA/ubA` 拼装（详见 `src/legged_wbc/src/WeightedWbc.cpp`）；
  分层 WBC 用 `HoQp` 在每层调用 qpOASES 求解低维 QP（见 `HoQp.cpp`）。

**Demo 3**：`demo_qpoases.cpp` 用上面同一 QP（与 HPIPM 测试数据一致）做冷启动 + 修改 `g` 热启动，打印
`nWSR/obj/x/dual` 并验证等式残差；示例输出（前次运行）：`cold start: nWSR=2 obj=2 x=[0.5,0.5]`；
`hot start: nWSR=0 obj=2.15`（热启动 0 次迭代）。

### 2.3 HPIPM：内点法 QP / 结构化 OCP-QP

**源码示例（本地）**：`third_party/src/hpipm/`
* `test_problems/test_d_dense.c`：dense QP 全流程（dim → qp → sol → ipm_arg → ipm_ws → solve → 取 v/ls/us/pi/lam），
  本专题 `demo_hpipm_dense.cpp` 就是它的精简版；
* `test_problems/test_d_ocp.c`：OCP-QP（多阶段 `A_k,B_k,Q_k,R_k,S_k,q_k,r_k` + 阶段 box/一般约束），
  `demo_hpipm_ocp.cpp` 是其精简版；
* `test_problems/test_d_cond.c`/`test_d_part_cond.c`：condensing/部分 condensing；`test_d_dense_qcqp.c`：QCQP；
  `archive/test_van_der_pol_sqp.c`：SQP+NLP 示例（理解 OCS2 SQP 思想很有帮助）；
* `third_party/ocs2/ocs2_sqp/hpipm_colcon/src/HpipmInterface.cpp`：**OCS2 如何把 OCP 的 QP 交给 HPIPM**
  （具体工程调用；读它比读 HPIPM 内部更快理解数据布局与生命周期）。

HPIPM 的 dense QP 使用流程（与 C API 一致）：
```
d_dense_qp_dim_memsize/create/set_all(nv, ne, nb, ng, ns, &dim)
→ d_dense_qp_memsize/create → set_H/g/A/b/idxb/lb/ub（+ C/lg/ug 等）
→ d_dense_qp_sol_memsize/create
→ d_dense_qp_ipm_arg_memsize/create → arg_set_default(SPEED, &arg) → 调参（iter_max/tol...）
→ d_dense_qp_ipm_ws_memsize/create
→ d_dense_qp_ipm_solve(&qp, &sol, &arg, &ws)
→ d_dense_qp_ipm_get_status / d_dense_qp_ipm_get_iter / d_dense_qp_sol_get_v
→ free(...)  // 注意手动归还每块 malloc 内存
```
HPIPM 的 OCP-QP 则按阶段组织（`nx[N+1], nu[N+1], nbx/nbu/ng/ns` + `A_k(2x2), B_k, Q_k, R_k, S_k, q_k, r_k`
以及逐阶段的 `idxbx/lbx/ubx/idxbu/lbu/ubu` 等），底层用压缩/结构化 KKT + Riccati 递推求解；
在 MPC/SQP 里每个 horizon 只需组装一次数据结构，反复更新数值并 solve（OCS2 的 `HpipmInterface` 即如此）。
**优势**：单次求解时间可预测、适合 10~100+ 阶段的链式/树式轨迹优化；**代价**：需要理解数据布局/内存管理；
`d_dense_qp_sol_get_obj` 未必填充（demo 中手动用 `1/2 x^T H x + g^T x` 计算，避免误读 0）。

**Demo 4**：`demo_hpipm_dense.cpp` 与上级 `test_d_dense.c` 相同数据（`nv=2, ne=1, nb=2`），预期 `status=0 iter=5 obj=2 x=[0.5,0.5]`。
**Demo 5**：`demo_hpipm_ocp.cpp` 求解 20 阶段 1D 双积分器 LQR + `|u|≤0.5`、`x0=[1,0]`，打印阶段状态/输入、
`status/iter/cost/max|u|/动力学残差`（预期 `status=0`、`max|u|<=0.5`、动力学残差 ~`1e-16`；可改 `N/dt/Q/R/Qf` 观察解变化）。

### 2.4 为什么 HPIPM 之下还有 BLASFEO？

* HPIPM 的每个 Newton 迭代要反复做大量小块矩阵分解/乘加（阶段内的 KKT、Riccati 递推、求解线性系统）；
* BLASFEO 专门为这种 **小/中规模稠密块**（例如 4×4 ~ 42×42，WBC/MPC 的典型块）提供：
  * **packed panel-major 存储**（`blasfeo_dmat`），按 SIMD 寄存器布局组织，减少 cache miss/转置开销；
  * 高性能 kernel（`X64_AUTOMATIC` 会按 CPU 特性选 AVX2/FMA 等），在 ARM 上选 NEON；
  * 完整 BLAS/LAPACK 子集（`dgemm/dsyrk/dpotrf/dtrsv/dgetrf/...`，见 `blasfeo_d_blasfeo_api.h`）。
* 代价：API 是 C 风格（需手动 pack/unpack、矩阵/向量指针+行列偏移），不像 Eigen 那样适合高层业务逻辑；
  数据在 packed 格式里不能直接像普通数组下标访问（用 `blasfeo_pack_*`/`unpack_*`/`BLASFEO_DMATEL`）。
* 因此：**业务建模用 Eigen（或 OCS2 的 `vector_t/matrix_t`），高性能小块内核交给 BLASFEO/HPIPM 内部**。

**源码示例（本地）**：`third_party/src/blasfeo/examples/`
* `getting_started.c`：分配 `blasfeo_dmat/dvec`、pack 列主序数据、`blasfeo_dgemm_nt`、打印；
* `example_d_lu_factorization.c`：LU 分解与回代；`example_d_lq_factorization.c`：LQ 分解；
* `example_d_riccati_recursion.c` / `example_s_riccati_recursion.c` / `example_tree_riccati_recursion.c`：
  **Riccati 递推求解 LQR/最优控制**（展示 BLASFEO 如何服务最优控制；公式与 HPIPM 内部 Riccati 一致）。

**Demo 2**：`demo_blasfeo.cpp`：与 Eigen 互验：4x4 SPD 矩阵 `A = M^T M + nI`，
`blasfeo_pack_dmat` → `blasfeo_dpotrf_l` → `blasfeo_dtrsv_lnn`(L y=b) → `blasfeo_dtrsv_ltn`(L^T x=y)；
对比 Eigen `A.llt().solve(b)`（差 ~`1e-17`）；再 `blasfeo_dgemm_nn` 计算 `A*A` 与 Eigen 对比（~`1e-15`）。
注意 C++ 中必须 `extern "C" { #include <blasfeo.h> }`（BLASFEO 是 C 头文件；HPIPM 同理）。

### 2.5 联合对比 Demo：`demo_compare.cpp`

同一 dense QP（`H=[[4,1],[1,2]], g=[1,1], x0+x1=1, x0∈[-1,1.5], x1∈[-1,0.5]`）分别用
qpOASES 与 HPIPM 求解，比较 primal 解与目标值。预期两解差 ~`1e-16`、目标值差 ~`1e-15`。
这个例子对应真实系统里的两种场景：
* OCS2 SQP 每次迭代 → HPIPM 解结构化 QP（MPC 的轨迹优化）；
* WBC 每个 500Hz 周期 → qpOASES 解小规模加权/分层 QP（`WeightedWbc/HoQp`）。

### 2.6 四个库之间的对应关系（工程选型速查）

| 需求 | 推荐库/方式 |
|---|---|
| 组装任务矩阵/Hessian/约束、状态估计 KF 矩阵、后处理/离线分析 | **Eigen**（固定小尺寸用 `Matrix<double,6,6>` 避免堆分配） |
| 解标准小规模 QP（几十变量以内、500Hz~1kHz 实时、需要热启动） | **qpOASES**（`QProblem`；WBC 已封装在 `WeightedWbc/HoQp`） |
| 解 OCP 结构化 QP（MPC horizon、链式动力学、内点法稳定迭代数） | **HPIPM**（OCP-QP 接口；OCS2 SQP 已封装在 `HpipmInterface`） |
| 高速小矩阵 BLAS/LAPACK（HPIPM/BLASFEO 内部/Riccati/LQ 因子化） | **BLASFEO**（一般通过 HPIPM 间接使用） |
| 求解不可行诊断/稀疏大问题/参数化 QP | qpOASES 的稀疏接口/Options；HPIPM 的 cond/partial-cond；调容差与正则 |

---

## 3. 结合运控代码：求解器怎么被真正调用

### 3.1 WBC (`WeightedWbc.cpp`) 的 QP 组装

```cpp
Task constraints = formulateConstraints();          // 等式+不等式约束 (EOM, torque limit, friction cone, no-contact)
Task weighedTask = formulateWeightedTasks(...);     // 加权跟踪任务 (swingLeg, baseAccel, contactForce)
H = weighedTask.a_.transpose()*weighedTask.a_;      // 最小二乘形式 → 二次型
g = -weighedTask.a_.transpose()*weighedTask.b_;
A << constraints.a_, constraints.d_;                // 等式 + 不等式行拼接
lbA << constraints.b_, -INFTY;  ubA << constraints.b_, constraints.f_;
QProblem qp(42, numConstraints); qp.init(H,g,A,nullptr,nullptr,lbA,ubA,nWSR);
qp.getPrimalSolution(z); return z.tail(12);         // [qdd(18), f_c(12), tau(12)] → 取 tau
```
对应数学：`constraints.a_ z = constraints.b_`（EOM、接触约束）、`constraints.d_ z ≤ constraints.f_`（摩擦锥/力矩限幅），
目标通过权重矩阵加权。**你可以只改 `Task`/权重/约束而不接触 qpOASES 内部**；遇到 `ERROR: ...` 或解异常时按
§4 的排错清单检查矩阵维度/可行性/尺度。

### 3.2 分层 WBC (`HoQp.cpp`)：零空间/层级 QP

`HoQp` 把任务按优先级逐层求解：每层解一个 QP（含 slack 处理不可行软约束），下一层叠加高层等式约束的零空间投影，
本质是 §1.3 零空间方法在多任务/不等式约束上的推广。`HierarchicalWbc::update` 把任务分三层：
`task0 = EOM + torque limits + friction cone + no-contact`（硬约束最高优先级）
`task1 = baseAccel + swingLeg`
`task2 = contactForce`。调试层级优先级冲突时对比 `WeightedWbc` 与 `HierarchicalWbc` 的输出最直观。

### 3.3 OCS2 SQP 与 HPIPM

`OCS2` 的每次 SQP 迭代：
1. 在当前轨迹附近线性化动力学/约束/二次化代价 → 得到多阶段结构化 QP（变量是各阶段状态/输入增量，
   约束如 `δx_{k+1}=A_k δx_k + B_k δu_k`）；
2. 通过 `ocs2_sqp` 的 `HpipmInterface`（`third_party/ocs2/ocs2_sqp/hpipm_colcon/src/HpipmInterface.cpp`）
   把数据填进 HPIPM OCP-QP 结构并求解（Riccati/condensing 内点法）；
3. 用 QP 解做线搜索/约束投影，更新轨迹；日志见 `log/sqp/log_*.txt`（每行对应迭代数据），benchmark 见退出日志
   （LQ Approximation / Solve QP / Linesearch / Compute Controller）。
4. 你通常只需关心：`SqpSettings`（最大迭代数、线搜索、步长 dt、容差、logFilePath、线程）、
   `task.info` 中 Q/R、约束软硬设置、CppAD 是否正确；不要直接调 BLASFEO/HPIPM API 来改算法。

---

## 4. 编译、运行 Demo 与排错

```bash
cd legged_mujoco
source scripts/env.sh     # 清理 /opt/openrobots 污染并加载 vendored 库路径
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j4 --target demo_eigen demo_blasfeo demo_qpoases \
                               demo_hpipm_dense demo_hpipm_ocp demo_compare
./build/examples/demo_eigen
./build/examples/demo_blasfeo
./build/examples/demo_qpoases
./build/examples/demo_hpipm_dense
./build/examples/demo_hpipm_ocp
./build/examples/demo_compare
```
（若没有源码环境变量，也可 `env -i PATH=/usr/bin:/bin HOME=$HOME ./build/examples/demo_eigen`，二进制通过 RPATH 找到工作区库。）

常见排错：
| 现象 | 原因/处理 |
|---|---|
| `undefined reference to blasfeo_...` | C 头文件未用 `extern "C" { ... }` 包裹，C++ 名字修饰不匹配 |
| `gladLoadGL error` / 窗口问题 | 与 solver demo 无关；用 `source scripts/env.sh`（WSL 自动 `LIBGL_ALWAYS_SOFTWARE=1`） |
| HPIPM `status != 0` / iter 达上限 | 检查约束可行性/尺度、H 正定、`idxb` 覆盖所有 box 约束、`arg` 容差/`iter_max`；先跑 `demo_hpipm_dense` 验证最小流程 |
| HPIPM 结果 obj=0 | `d_dense_qp_sol_get_obj` 未计算；手动用解 `x` 计算 `1/2 x^T H x + g^T x`（如 demo 所示） |
| qpOASES 解不满足约束/返回异常 | `nWSR` 太小（返回实际迭代数）、约束矛盾/线性相关、`lb>ub`/`lbA>ubA`、尺度问题；WBC 里检查 `Task` 矩阵行列数是否一致 |
| qpOASES 矩阵顺序错 | Dense 矩阵按列主序；对称矩阵虽无所谓，但一般约束 `A` 必须按列主序排列（或转成 `DenseMatrix` 传 `rowMajor` 参数，见源码示例） |
| Eigen 编译慢/运行分配多 | 热路径使用固定尺寸 `Matrix<double,N,M>`、把矩阵放循环外、避免 `auto` 表达式反复求值导致重复计算；`VectorXd` 动态适合原型 |
| BLASFEO crash / illegal instruction | 编译目标 CPU 特性与运行 CPU 不匹配（如只支持 SSE 却编了 AVX2）；`demo_blasfeo` 的 `blasfeo_processor_*` 检查版本信息；本项目用 `X64_AUTOMATIC`，换机器时用脚本重建 |

---

## 5. 练习建议（由浅入深）

1. **分解与条件数**：把 `demo_eigen` 的随机 SPD 换成 Hilbert 矩阵 `H(i,j)=1/(i+j-1)`（SPD 但病态），
   比较 LLT/LDLT/QR/SVD 的残差与相对误差；再用 `SelfAdjointEigenSolver` 打印条件数解释差异。
2. **KKT 推导与验证**：手推 §1.3 KKT，自己用 `Eigen::LDLT`/`PartialPivLU` 实现，验证平稳性/可行性；
   然后改用零空间法（`demo_eigen` 已有）比较约束数 m 变化时的计算量。
3. **理解层次 QP**：在 `apps/test_hoqp.cpp` 基础上加第三层任务/新增 slack，观察解；对照 `HoQp.cpp`
   的零空间投影公式（哪些矩阵对应 §1.3 的 Z/H_red）。
4. **qpOASES 主动集**：修改 `demo_qpoases.cpp`：去掉等式约束只留 bounds（改用 `QProblemB`），观察 `nWSR`；
   制造矛盾约束（`lb > ub`）看返回状态/异常处理；调 `Options`（`printLevel`/`enableEqualities`/`numRefinementSteps`）。
5. **HPIPM dense → OCP**：在 `demo_hpipm_dense.cpp` 增加一般不等式约束 `C x <= d_lg/ug`（不要把 C 当作变量界，
   理解 `nb` vs `ng` 的区别）；在 `demo_hpipm_ocp.cpp` 修改 `N/dt/Q/R/Qf`，观察控制饱和、终端状态、cost 与 iter。
6. **WBC 权重实验**：改 `config/a1/task.info` 的 `weight`（swingLeg/baseAccel/contactForce）与 `Q/R`，
   跑 `run_sim 1000 trot 0.3 0 0 gt` 对比日志/轨迹；再切换 `HierarchicalWbc`（见 `docs/USAGE_DEVELOPMENT.md`）
   并解释为什么某些约束在高优先级任务中变化不同。
7. **阅读最优控制示例**：读 `third_party/src/blasfeo/examples/example_d_riccati_recursion.c`，理解 LQR 的
   backward Riccati 递推如何用矩阵分解/回代实现；对照 `third_party/ocs2/ocs2_sqp/hpipm_colcon/src/HpipmInterface.cpp`
   看 OCS2 如何将多阶段 QP 映射到 HPIPM 的 `d_ocp_qp` 数据结构。
8. **性能测量**：用 `std::chrono::steady_clock` 测 `demo_qpoases` / `demo_hpipm_dense` / Eigen 求解多次平均值，
   体会“求解算法复杂度 + 小矩阵实现”对整体实时预算（MPC 100Hz=10ms、WBC 500Hz=2ms）的影响。

---

## 6. 一页总结

* **数学层**：会选分解（SPD→LLT，对称不定/KKT→LDLT，通用→LU/QR，稳健/诊断→SVD），理解条件数与正则化；
  会写等式约束 QP 的 KKT 与零空间法。
* **QP 层**：知道标准 QP 形式与 KKT/互补松弛；qpOASES=主动集（小规模实时、热启动、WBC）；
  HPIPM=内点法（dense/结构化 OCP-QP、MPC/SQP）。
* **工程层**：Eigen 写业务/组装；BLASFEO/HPIPM/OCS2 负责高性能求解；你通过 OCS2 的 `LeggedInterface`、
  WBC 的 `Task`/`WeightedWbc`/`HoQp` 等接口工作，无需读其内部实现；需要扩展/排错时按本文档的
  API 生命周期、约束可行性、尺度/条件数、日志与 demo 逐步定位。
