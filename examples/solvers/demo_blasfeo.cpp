// BLASFEO demo: packed small matrices, matrix-matrix multiply, Cholesky solve,
// cross-checked against Eigen.
extern "C" {
#include <blasfeo.h>
}

#include <Eigen/Dense>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace Eigen;

int main() {
  std::srand(0);  // 随机种子，确保可重复性
  char supportString[64];
  blasfeo_processor_library_string(supportString);
  std::cout << "== BLASFEO ==\nLibrary target requirements:" << supportString << "\n";
  int features = 0;
  if (blasfeo_processor_cpu_features(&features)) {
    blasfeo_processor_feature_string(features, supportString);
    std::cout << "CPU supports: " << supportString << "\n";
  }

  const int n = 4;
  MatrixXd M = MatrixXd::Random(n, n);
  MatrixXd A = M.transpose() * M + n * MatrixXd::Identity(n, n);  // SPD
  VectorXd b = VectorXd::Random(n);

  // BLASFEO uses aligned packed (panel-major) matrices; pack from column-major doubles.
  struct blasfeo_dmat sA, sL, sC;
  struct blasfeo_dvec sb, sx;
  blasfeo_allocate_dmat(n, n, &sA);
  blasfeo_allocate_dmat(n, n, &sL);
  blasfeo_allocate_dmat(n, n, &sC);
  blasfeo_allocate_dvec(n, &sb);
  blasfeo_allocate_dvec(n, &sx);

  blasfeo_pack_dmat(n, n, A.data(), n, &sA, 0, 0);  // Eigen default is column-major
  blasfeo_pack_dvec(n, b.data(), 1, &sb, 0);

  // --- 1) Cholesky factorization A = L L^T and solve A x = b ---
  blasfeo_dpotrf_l(n, &sA, 0, 0, &sL, 0, 0);
  blasfeo_dtrsv_lnn(n, &sL, 0, 0, &sb, 0, &sx, 0);  // L y = b
  blasfeo_dtrsv_ltn(n, &sL, 0, 0, &sx, 0, &sx, 0);  // L^T x = y

  std::vector<double> x(n);
  blasfeo_unpack_dvec(n, &sx, 0, x.data(), 1);
  VectorXd x_blasfeo = Map<VectorXd>(x.data(), n);
  VectorXd x_eigen = A.llt().solve(b);
  std::cout << "Cholesky solve: |x_BLASFEO - x_Eigen| = " << (x_blasfeo - x_eigen).norm()
            << ", |A x - b| = " << (A * x_blasfeo - b).norm() << "\n";
  std::cout << "  x_BLASFEO = [" << x_blasfeo.transpose() << "]\n";

  // --- 2) Dense GEMM C = A * A ---
  blasfeo_dgemm_nn(n, n, n, 1.0, &sA, 0, 0, &sA, 0, 0, 0.0, &sC, 0, 0, &sC, 0, 0);
  std::vector<double> C(n * n);
  blasfeo_unpack_dmat(n, n, &sC, 0, 0, C.data(), n);
  MatrixXd C_blasfeo = Map<Matrix<double, Dynamic, Dynamic, ColMajor>>(C.data(), n, n);
  std::cout << "GEMM A*A: |C_BLASFEO - A*A| = " << (C_blasfeo - A * A).norm() << "\n";

  blasfeo_free_dvec(&sx);
  blasfeo_free_dvec(&sb);
  blasfeo_free_dmat(&sC);
  blasfeo_free_dmat(&sL);
  blasfeo_free_dmat(&sA);
  return 0;
}
