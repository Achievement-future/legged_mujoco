// Joint comparison demo: same dense QP solved by qpOASES (active set) and HPIPM (IPM).
#include <qpOASES.hpp>

#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>

#include <blasfeo_target.h>
#include <blasfeo_common.h>
#include <blasfeo_d_aux.h>

extern "C" {
#include <hpipm_d_dense_qp.h>
#include <hpipm_d_dense_qp_dim.h>
#include <hpipm_d_dense_qp_sol.h>
#include <hpipm_d_dense_qp_ipm.h>
}

int main() {
  std::cout << "== Same QP: qpOASES vs HPIPM ==\n";
  // min 1/2 x^T H x + g^T x,  x0+x1=1,  -1<=x0<=1.5, -1<=x1<=0.5
  const double H[4] = {4.0, 1.0, 1.0, 2.0};
  const double g[2] = {1.0, 1.0};
  const double A[2] = {1.0, 1.0};
  const double b[1] = {1.0};
  const double lb[2] = {-1.0, -1.0};
  const double ub[2] = {1.5, 0.5};
  const int idxb[2] = {0, 1};

  // --- qpOASES ---
  double x_qp[2] = {0, 0};
  double obj_qp = 0.0;
  {
    qpOASES::QProblem qp(2, 1);
    qpOASES::Options opt;
    opt.printLevel = qpOASES::PL_NONE;
    opt.enableEqualities = qpOASES::BT_TRUE;
    qp.setOptions(opt);
    qpOASES::int_t nWSR = 50;
    const double lbA[1] = {1.0}, ubA[1] = {1.0};
    qp.init(const_cast<double*>(H), const_cast<double*>(g), const_cast<double*>(A),
            const_cast<double*>(lb), const_cast<double*>(ub),
            const_cast<double*>(lbA), const_cast<double*>(ubA), nWSR);
    qp.getPrimalSolution(x_qp);
    obj_qp = qp.getObjVal();
  }

  // --- HPIPM dense ---
  double x_hp[2] = {0, 0};
  double obj_hp = 0.0;
  {
    const int nv = 2, ne = 1, nb = 2, ng = 0, ns = 0;
    hpipm_size_t dim_size = d_dense_qp_dim_memsize();
    void* dim_mem = std::malloc(dim_size);
    struct d_dense_qp_dim dim;
    d_dense_qp_dim_create(&dim, dim_mem);
    d_dense_qp_dim_set_all(nv, ne, nb, ng, ns, &dim);

    void* qp_mem = std::malloc(d_dense_qp_memsize(&dim));
    struct d_dense_qp qp;
    d_dense_qp_create(&dim, &qp, qp_mem);
    d_dense_qp_set_H(const_cast<double*>(H), &qp);
    d_dense_qp_set_g(const_cast<double*>(g), &qp);
    d_dense_qp_set_A(const_cast<double*>(A), &qp);
    d_dense_qp_set_b(const_cast<double*>(b), &qp);
    d_dense_qp_set_idxb(const_cast<int*>(idxb), &qp);
    d_dense_qp_set_lb(const_cast<double*>(lb), &qp);
    d_dense_qp_set_ub(const_cast<double*>(ub), &qp);

    void* sol_mem = std::malloc(d_dense_qp_sol_memsize(&dim));
    struct d_dense_qp_sol sol;
    d_dense_qp_sol_create(&dim, &sol, sol_mem);

    void* arg_mem = std::malloc(d_dense_qp_ipm_arg_memsize(&dim));
    struct d_dense_qp_ipm_arg arg;
    d_dense_qp_ipm_arg_create(&dim, &arg, arg_mem);
    d_dense_qp_ipm_arg_set_default(SPEED, &arg);

    void* ws_mem = std::malloc(d_dense_qp_ipm_ws_memsize(&dim, &arg));
    struct d_dense_qp_ipm_ws ws;
    d_dense_qp_ipm_ws_create(&dim, &arg, &ws, ws_mem);
    d_dense_qp_ipm_solve(&qp, &sol, &arg, &ws);

    d_dense_qp_sol_get_v(&sol, x_hp);
    obj_hp = 0.0;
    for (int i = 0; i < 2; ++i) {
      for (int j = 0; j < 2; ++j) obj_hp += 0.5 * x_hp[i] * H[i + 2 * j] * x_hp[j];
      obj_hp += g[i] * x_hp[i];
    }

    std::free(ws_mem);
    std::free(arg_mem);
    std::free(sol_mem);
    std::free(qp_mem);
    std::free(dim_mem);
  }

  std::cout << std::fixed << std::setprecision(8)
            << "qpOASES: x=[" << x_qp[0] << ", " << x_qp[1] << "] obj=" << obj_qp << "\n"
            << "HPIPM  : x=[" << x_hp[0] << ", " << x_hp[1] << "] obj=" << obj_hp << "\n"
            << "|x_qpOASES - x_HPIPM| = " << std::scientific << std::hypot(x_qp[0] - x_hp[0], x_qp[1] - x_hp[1])
            << "  |obj diff| = " << std::abs(obj_qp - obj_hp) << "\n";
  return 0;
}
