// qpOASES demo: online active-set QP solver (same API style used by legged_wbc).
//   min 1/2 x^T H x + g^T x
//   s.t. lb <= x <= ub,  lbA <= A x <= ubA
#include <qpOASES.hpp>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

using namespace qpOASES;

static void report(const char* title, qpOASES::QProblem& qp, int nWSR, const real_t* x, const real_t* y) {
  std::cout << title << ": nWSR=" << nWSR << " obj=" << qp.getObjVal() << " x=[" << x[0] << ", " << x[1]
            << "] dual=[" << y[0] << ", " << y[1] << ", " << y[2] << "]\n";
}

int main() {
  std::cout << "== qpOASES ==\n";
  // H is symmetric: [[4,1],[1,2]]; qpOASES dense matrices are column-major.
  real_t H[4] = {4.0, 1.0, 1.0, 2.0};
  real_t g[2] = {1.0, 1.0};
  real_t A[2] = {1.0, 1.0};  // 1 x 2 equality row: x0 + x1 = 1
  real_t lb[2] = {-1.0, -1.0}, ub[2] = {1.5, 0.5};
  real_t lbA[1] = {1.0}, ubA[1] = {1.0};

  QProblem qp(2, 1);  // 2 variables, 1 linear constraint
  Options options;
  options.printLevel = PL_LOW;
  options.enableEqualities = BT_TRUE;
  qp.setOptions(options);

  int_t nWSR = 20;
  qp.init(H, g, A, lb, ub, lbA, ubA, nWSR);
  real_t x[2];
  real_t y[2 + 1];  // [dual bounds (2), dual constraints (1)]
  qp.getPrimalSolution(x);
  qp.getDualSolution(y);
  report("cold start", qp, static_cast<int>(nWSR), x, y);

  // Verify constraints and objective: 1/2 x'Hx + g'x
  const double eq = x[0] + x[1] - 1.0;
  const double obj = 0.5 * (H[0] * x[0] * x[0] + 2.0 * H[1] * x[0] * x[1] + H[3] * x[1] * x[1]) +
                     g[0] * x[0] + g[1] * x[1];
  std::cout << std::fixed << std::setprecision(6) << "  equality residual=" << std::scientific << eq
            << "  recomputed obj=" << obj << "\n";

  // Online active-set hot start: change linear cost only (like MPC/WBC receding horizon).
  real_t g_new[2] = {1.5, 0.8};
  nWSR = 20;
  qp.hotstart(g_new, lb, ub, lbA, ubA, nWSR);
  qp.getPrimalSolution(x);
  qp.getDualSolution(y);
  report("hot start ", qp, static_cast<int>(nWSR), x, y);
  std::cout << "  hot-start equality residual=" << std::scientific << (x[0] + x[1] - 1.0) << "\n";
  return 0;
}
