// HPIPM demo 1: dense QP solved by interior-point method.
//   min 1/2 x^T H x + g^T x
//   s.t. A x = b   (equality), lb <= x <= ub
// Data matches upstream hpipm/test_problems/test_d_dense.c.
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <iomanip>

#include <blasfeo_target.h>
#include <blasfeo_common.h>
#include <blasfeo_d_aux_ext_dep.h>
#include <blasfeo_d_aux.h>

extern "C" {
#include <hpipm_d_dense_qp.h>
#include <hpipm_d_dense_qp_dim.h>
#include <hpipm_d_dense_qp_sol.h>
#include <hpipm_d_dense_qp_ipm.h>
}

int main() {
  std::cout << "== HPIPM dense QP ==\n";

  const int nv = 2, ne = 1, nb = 2, ng = 0, ns = 0;
  double H[] = {4.0, 1.0, 1.0, 2.0};  // column-major
  double g[] = {1.0, 1.0};
  double A[] = {1.0, 1.0};
  double b[] = {1.0};
  double lb[] = {-1.0, -1.0};
  double ub[] = {1.5, 0.5};
  int idxb[] = {0, 1};

  // dim
  hpipm_size_t dim_size = d_dense_qp_dim_memsize();
  void* dim_mem = std::malloc(dim_size);
  struct d_dense_qp_dim dim;
  d_dense_qp_dim_create(&dim, dim_mem);
  d_dense_qp_dim_set_all(nv, ne, nb, ng, ns, &dim);

  // qp data
  hpipm_size_t qp_size = d_dense_qp_memsize(&dim);
  void* qp_mem = std::malloc(qp_size);
  struct d_dense_qp qp;
  d_dense_qp_create(&dim, &qp, qp_mem);
  d_dense_qp_set_H(H, &qp);
  d_dense_qp_set_g(g, &qp);
  d_dense_qp_set_A(A, &qp);
  d_dense_qp_set_b(b, &qp);
  d_dense_qp_set_idxb(idxb, &qp);
  d_dense_qp_set_lb(lb, &qp);
  d_dense_qp_set_ub(ub, &qp);

  // solution
  hpipm_size_t sol_size = d_dense_qp_sol_memsize(&dim);
  void* sol_mem = std::malloc(sol_size);
  struct d_dense_qp_sol sol;
  d_dense_qp_sol_create(&dim, &sol, sol_mem);

  // ipm arg
  hpipm_size_t arg_size = d_dense_qp_ipm_arg_memsize(&dim);
  void* arg_mem = std::malloc(arg_size);
  struct d_dense_qp_ipm_arg arg;
  d_dense_qp_ipm_arg_create(&dim, &arg, arg_mem);
  d_dense_qp_ipm_arg_set_default(SPEED, &arg);
  int iter_max = 50;
  d_dense_qp_ipm_arg_set_iter_max(&iter_max, &arg);

  // ipm workspace
  hpipm_size_t ws_size = d_dense_qp_ipm_ws_memsize(&dim, &arg);
  void* ws_mem = std::malloc(ws_size);
  struct d_dense_qp_ipm_ws ws;
  d_dense_qp_ipm_ws_create(&dim, &arg, &ws, ws_mem);

  d_dense_qp_ipm_solve(&qp, &sol, &arg, &ws);
  int status = 0, iter = 0;
  d_dense_qp_ipm_get_status(&ws, &status);
  d_dense_qp_ipm_get_iter(&ws, &iter);

  double v[nv];
  d_dense_qp_sol_get_v(&sol, v);
  // HPIPM does not always fill sol.obj; compute 1/2 x^T H x + g^T x directly.
  double obj = 0.0;
  for (int i = 0; i < nv; ++i) {
    for (int j = 0; j < nv; ++j) obj += 0.5 * v[i] * H[i + nv * j] * v[j];
    obj += g[i] * v[i];
  }
  std::cout << "status=" << status << " (0=success) iter=" << iter << " obj=" << obj
            << "\n  x=[" << v[0] << ", " << v[1] << "]\n"
            << "  equality residual=" << std::scientific << (v[0] + v[1] - 1.0)
            << "\n  bounds ok: " << ((v[0] >= lb[0] - 1e-6 && v[0] <= ub[0] + 1e-6 &&
                                      v[1] >= lb[1] - 1e-6 && v[1] <= ub[1] + 1e-6)
                                        ? "yes"
                                        : "no")
            << "\n";

  std::free(ws_mem);
  std::free(arg_mem);
  std::free(sol_mem);
  std::free(qp_mem);
  std::free(dim_mem);
  return 0;
}
