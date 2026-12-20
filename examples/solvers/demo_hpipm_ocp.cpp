// HPIPM demo 2: OCP-structured QP (optimal control problem QP) solved by HPIPM IPM.
// Simple 1-D double integrator with input bounds:
//   x_{k+1} = A x_k + B u_k,  |u_k| <= 0.5,  x_0 fixed
//   cost = sum_k 0.5 x_k^T Q x_k + 0.5 R u_k^2 + 0.5 x_N^T Qf x_N
# include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <vector>

#include <blasfeo_target.h>
#include <blasfeo_common.h>
#include <blasfeo_d_aux_ext_dep.h>
#include <blasfeo_d_aux.h>

extern "C" {
#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_sol.h>
#include <hpipm_d_ocp_qp_ipm.h>
}

int main() {
  std::cout << "== HPIPM OCP-QP (double integrator) ==\n";
  const int N = 20;
  const int nx = 2, nu = 1;
  const double dt = 0.1;

  // Stage dimensions.
  std::vector<int> nxv(N + 1, nx), nuv(N + 1, nu), nbx(N + 1, 0), nbu(N + 1, 0), ng(N + 1, 0), ns(N + 1, 0);
  nuv[N] = 0;
  nbu[N] = 0;
  nbx[0] = 2;  // fix initial state x0 via box bounds
  for (int k = 0; k < N; ++k) nbu[k] = 1;  // input bounds

  // Dynamics A = [[1, dt], [0, 1]] (column-major), B = [0.5 dt^2, dt].
  const double A[4] = {1.0, 0.0, dt, 1.0};
  const double B[2] = {0.5 * dt * dt, dt};
  const double Q[4] = {10.0, 0.0, 0.0, 1.0};  // diag(10, 1)
  const double R[1] = {0.1};
  const double Qf[4] = {100.0, 0.0, 0.0, 10.0};  // terminal diag(100, 10)
  const double zero2[2] = {0.0, 0.0};
  const double zero1[1] = {0.0};
  const double zeroS[2] = {0.0, 0.0};
  const double x0[2] = {1.0, 0.0};
  const int idxbx0[2] = {0, 1};
  const int idxbu[1] = {0};
  const double lbu[1] = {-0.5};
  const double ubu[1] = {0.5};

  // QP dimensions.
  std::vector<int> nux;
  const hpipm_size_t dim_size = d_ocp_qp_dim_memsize(N);
  void* dim_mem = std::malloc(dim_size);
  struct d_ocp_qp_dim dim;
  d_ocp_qp_dim_create(N, &dim, dim_mem);
  d_ocp_qp_dim_set_all(nxv.data(), nuv.data(), nbx.data(), nbu.data(), ng.data(), ns.data(), &dim);

  // QP data.
  const hpipm_size_t qp_size = d_ocp_qp_memsize(&dim);
  void* qp_mem = std::malloc(qp_size);
  struct d_ocp_qp qp;
  d_ocp_qp_create(&dim, &qp, qp_mem);
  d_ocp_qp_set_all_zero(&qp);
  for (int k = 0; k < N; ++k) {
    d_ocp_qp_set_A(k, const_cast<double*>(A), &qp);
    d_ocp_qp_set_B(k, const_cast<double*>(B), &qp);
    d_ocp_qp_set_Q(k, const_cast<double*>(Q), &qp);
    d_ocp_qp_set_R(k, const_cast<double*>(R), &qp);
    d_ocp_qp_set_S(k, const_cast<double*>(zeroS), &qp);
    d_ocp_qp_set_q(k, const_cast<double*>(zero2), &qp);
    d_ocp_qp_set_r(k, const_cast<double*>(zero1), &qp);
    d_ocp_qp_set_idxbu(k, const_cast<int*>(idxbu), &qp);
    d_ocp_qp_set_lbu(k, const_cast<double*>(lbu), &qp);
    d_ocp_qp_set_ubu(k, const_cast<double*>(ubu), &qp);
  }
  d_ocp_qp_set_Q(N, const_cast<double*>(Qf), &qp);
  d_ocp_qp_set_q(N, const_cast<double*>(zero2), &qp);
  d_ocp_qp_set_idxbx(0, const_cast<int*>(idxbx0), &qp);
  d_ocp_qp_set_lbx(0, const_cast<double*>(x0), &qp);
  d_ocp_qp_set_ubx(0, const_cast<double*>(x0), &qp);

  // Solution, IPM arg and workspace.
  const hpipm_size_t sol_size = d_ocp_qp_sol_memsize(&dim);
  void* sol_mem = std::malloc(sol_size);
  struct d_ocp_qp_sol sol;
  d_ocp_qp_sol_create(&dim, &sol, sol_mem);

  const hpipm_size_t arg_size = d_ocp_qp_ipm_arg_memsize(&dim);
  void* arg_mem = std::malloc(arg_size);
  struct d_ocp_qp_ipm_arg arg;
  d_ocp_qp_ipm_arg_create(&dim, &arg, arg_mem);
  d_ocp_qp_ipm_arg_set_default(SPEED, &arg);
  int iter_max = 60;
  d_ocp_qp_ipm_arg_set_iter_max(&iter_max, &arg);

  const hpipm_size_t ws_size = d_ocp_qp_ipm_ws_memsize(&dim, &arg);
  void* ws_mem = std::malloc(ws_size);
  struct d_ocp_qp_ipm_ws ws;
  d_ocp_qp_ipm_ws_create(&dim, &arg, &ws, ws_mem);

  d_ocp_qp_ipm_solve(&qp, &sol, &arg, &ws);
  int status = 0, iter = 0;
  d_ocp_qp_ipm_get_status(&ws, &status);
  d_ocp_qp_ipm_get_iter(&ws, &iter);

  std::vector<double> xk(nx), uk(nu);
  double maxDynResidual = 0.0, maxU = 0.0;
  double cost = 0.0;
  for (int k = 0; k <= N; ++k) {
    d_ocp_qp_sol_get_x(k, &sol, xk.data());
    const double stageCost = 0.5 * (xk[0] * xk[0] * Q[0] + xk[1] * xk[1] * Q[3]);
    if (k < N) {
      d_ocp_qp_sol_get_u(k, &sol, uk.data());
      maxU = std::max(maxU, std::abs(uk[0]));
      cost += stageCost + 0.5 * R[0] * uk[0] * uk[0];
      std::vector<double> xn(nx);
      d_ocp_qp_sol_get_x(k + 1, &sol, xn.data());
      const double pred0 = 1.0 * xk[0] + dt * xk[1] + B[0] * uk[0];
      const double pred1 = xk[1] + B[1] * uk[0];
      maxDynResidual = std::max(maxDynResidual, std::hypot(pred0 - xn[0], pred1 - xn[1]));
      if (k % 5 == 0) {
        std::cout << "  k=" << std::setw(2) << k << " x=[" << std::fixed << std::setprecision(3) << xk[0]
                  << ", " << xk[1] << "] u=" << uk[0] << "\n";
      }
    } else {
      cost += 0.5 * (xk[0] * xk[0] * Qf[0] + xk[1] * xk[1] * Qf[3]);
      std::cout << "  k=" << N << " x=[" << std::fixed << std::setprecision(3) << xk[0] << ", " << xk[1]
                << "] (terminal)\n";
    }
  }
  std::cout << "status=" << status << " (0=success) iter=" << iter << " cost=" << cost
            << " max|u|=" << maxU << " max dynamics residual=" << std::scientific << maxDynResidual << "\n";

  std::free(ws_mem);
  std::free(arg_mem);
  std::free(sol_mem);
  std::free(qp_mem);
  std::free(dim_mem);
  return 0;
}
