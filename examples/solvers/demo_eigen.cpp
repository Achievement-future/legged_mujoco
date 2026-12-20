// Eigen demo: factorizations, linear solve, eigenvalues, equality-constrained KKT,
// null-space method, SVD least squares.
#include <Eigen/Dense>

#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>

using namespace Eigen;

int main() {
  std::srand(0);  // deterministic random test data
  std::cout << "== Eigen " << EIGEN_WORLD_VERSION << "." << EIGEN_MAJOR_VERSION << "." << EIGEN_MINOR_VERSION << " ==\n";

  // ---------------------------------------------------------------------
  // 1) SPD linear system: compare factorizations
  // ---------------------------------------------------------------------
  const int n = 6;
  MatrixXd M = MatrixXd::Random(n, n);
  MatrixXd H = M.transpose() * M + 3.0 * MatrixXd::Identity(n, n);  // SPD
  VectorXd b = VectorXd::Random(n);

  VectorXd x_llt = H.llt().solve(b);
  auto report = [&](const char* name, const VectorXd& x) {
    std::cout << std::left << std::setw(6) << name << " |Hx-b|=" << std::scientific << (H * x - b).norm()
              << "  |x-x_LLT|=" << (x - x_llt).norm() << "\n";
  };
  report("LLT", x_llt);
  report("LDLT", H.ldlt().solve(b));
  report("LU", H.partialPivLu().solve(b));
  report("QR", H.colPivHouseholderQr().solve(b));
  report("SVD", H.jacobiSvd(ComputeThinU | ComputeThinV).solve(b));

  SelfAdjointEigenSolver<MatrixXd> es(H);
  const double lmin = es.eigenvalues().minCoeff();
  const double lmax = es.eigenvalues().maxCoeff();
  std::cout << "eigenvalues: min=" << lmin << " max=" << lmax << " cond=" << lmax / lmin << "\n\n";

  // ---------------------------------------------------------------------
  // 2) Equality-constrained QP via KKT system:
  //    min 1/2 x^T Hq x + g^T x  s.t. A x = d
  //    [ Hq  A^T ] [ x      ]   [ -g ]
  //    [ A   0   ] [ lambda ] = [  d ]
  // ---------------------------------------------------------------------
  const int nq = 4, me = 2;
  MatrixXd Mq = MatrixXd::Random(nq, nq);
  MatrixXd Hq = Mq.transpose() * Mq + 2.0 * MatrixXd::Identity(nq, nq);
  VectorXd g = VectorXd::Random(nq);
  MatrixXd A = MatrixXd::Random(me, nq);
  VectorXd d = VectorXd::Random(me);

  MatrixXd KKT(nq + me, nq + me);
  KKT << Hq, A.transpose(), A, MatrixXd::Zero(me, me);
  VectorXd rhs(nq + me);
  rhs << -g, d;

  VectorXd sol = KKT.ldlt().solve(rhs);  // symmetric indefinite: LDL^T with pivoting
  VectorXd x = sol.head(nq);
  VectorXd lambda = sol.tail(me);
  std::cout << "KKT solve (LDLT):\n"
            << "  |KKT*sol-rhs| = " << (KKT * sol - rhs).norm()
            << "\n  |A x - d|     = " << (A * x - d).norm()
            << "\n  |stationarity|= " << (Hq * x + g + A.transpose() * lambda).norm() << "\n";

  // Null-space method: x = x0 + Z y, solve reduced system Z^T Hq Z y = -Z^T(Hq x0 + g)
  FullPivLU<MatrixXd> lu(A);
  MatrixXd Z = lu.kernel();                                   // basis of null(A), 4 x 2
  VectorXd x0 = A.completeOrthogonalDecomposition().solve(d); // particular solution
  MatrixXd Hred = Z.transpose() * Hq * Z;
  VectorXd gred = Z.transpose() * (Hq * x0 + g);
  VectorXd y = -Hred.ldlt().solve(gred);
  VectorXd x_null = x0 + Z * y;
  std::cout << "null-space method: |x_null - x_KKT| = " << (x_null - x).norm() << "\n\n";

  // ---------------------------------------------------------------------
  // 3) Least squares / SVD pseudo-inverse
  // ---------------------------------------------------------------------
  MatrixXd G(3, 2);
  G << 1, 2, 3, 4, 5, 6;
  VectorXd rhs2(3);
  rhs2 << 1, 2, 3;
  VectorXd xls = G.bdcSvd(ComputeThinU | ComputeThinV).solve(rhs2);
  std::cout << "least squares: |G x - rhs| = " << (G * xls - rhs2).norm()
            << "  x = [" << xls.transpose() << "]\n";
  return 0;
}
