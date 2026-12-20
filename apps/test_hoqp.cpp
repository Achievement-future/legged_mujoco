// Standalone (gtest-free) port of legged_control's WBC HoQp test.
#include "legged_wbc/HoQp.h"

#include <cmath>
#include <iostream>

using namespace legged;

int main() {
  srand(0);
  Task task0, task1;
  task0.a_ = matrix_t::Random(2, 4);
  task0.b_ = vector_t::Ones(2);
  task0.d_ = matrix_t::Random(2, 4);
  task0.f_ = vector_t::Ones(2);
  task1 = task0;
  task1.a_ = matrix_t::Ones(2, 4);

  std::shared_ptr<HoQp> hoQp0 = std::make_shared<HoQp>(task0);
  std::shared_ptr<HoQp> hoQp1 = std::make_shared<HoQp>(task1, hoQp0);

  vector_t x0 = hoQp0->getSolutions();
  vector_t x1 = hoQp1->getSolutions();
  vector_t slack0 = hoQp0->getStackedSlackSolutions();
  vector_t slack1 = hoQp1->getStackedSlackSolutions();

  const scalar_t prec = 1e-6;
  bool ok = true;
  if (slack0.isApprox(vector_t::Zero(slack0.size()))) {
    ok &= (task0.a_ * x0).isApprox(task0.b_, prec);
  }
  if (slack1.isApprox(vector_t::Zero(slack1.size()))) {
    ok &= (task1.a_ * x1).isApprox(task1.b_, prec);
    ok &= (task0.a_ * x1).isApprox(task0.b_, prec);
  }
  vector_t y = task0.d_ * x0;
  for (int i = 0; i < y.size(); ++i) ok &= y[i] <= task0.f_[i] + slack0[i] + 1e-8;
  y = task1.d_ * x1;
  for (int i = 0; i < y.size(); ++i) ok &= y[i] <= task1.f_[i] + slack1[i] + 1e-8;

  std::cout << "HoQp two-task test: " << (ok ? "PASS" : "FAIL") << std::endl;
  return ok ? 0 : 1;
}
