// Direct Pinocchio demo (used through OCS2 PinocchioInterface): model loading,
// forward kinematics, frame Jacobian, mass matrix, gravity / RNEA.
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include <Eigen/Dense>
#include <iostream>
#include <string>
#include <vector>

int main() {
  const std::string projectDir = LEGGED_MUJOCO_SOURCE_DIR;
  const std::string urdfFile = projectDir + "/config/assets/a1.urdf";
  const std::vector<std::string> jointNames{"LF_HAA", "LF_HFE", "LF_KFE", "LH_HAA", "LH_HFE", "LH_KFE",
                                             "RF_HAA", "RF_HFE", "RF_KFE", "RH_HAA", "RH_HFE", "RH_KFE"};
  // OCS2 PinocchioInterface uses [base position(3), base ZYX(3), joints(12)] for q.
  ocs2::PinocchioInterface pinocchio = ocs2::centroidal_model::createPinocchioInterface(urdfFile, jointNames);
  const auto& model = pinocchio.getModel();
  auto& data = pinocchio.getData();
  std::cout << "Pinocchio model: nq=" << model.nq << " nv=" << model.nv << " nframes=" << model.nframes << "\n";

  Eigen::VectorXd q = Eigen::VectorXd::Zero(model.nq);
  q.head<3>() = Eigen::Vector3d(0.0, 0.0, 0.3208);  // base position (world)
  q.segment<3>(3).setZero();                         // base ZYX orientation
  q.tail(12) << -0.20, 0.72, -1.44, -0.20, 0.72, -1.44, 0.20, 0.72, -1.44, 0.20, 0.72, -1.44;

  pinocchio::forwardKinematics(model, data, q);
  pinocchio::computeJointJacobians(model, data, q);
  pinocchio::updateFramePlacements(model, data);

  Eigen::Vector3d footSum = Eigen::Vector3d::Zero();
  for (const std::string& foot : {"LF_FOOT", "LH_FOOT", "RF_FOOT", "RH_FOOT"}) {
    const auto frameId = model.getFrameId(foot);
    Eigen::Matrix<double, 6, Eigen::Dynamic> jac(6, model.nv);
    jac.setZero();
    pinocchio::getFrameJacobian(model, data, frameId, pinocchio::LOCAL_WORLD_ALIGNED, jac);
    const auto pos = data.oMf[frameId].translation();
    footSum += pos;
    std::cout << "  " << foot << ": pos=[" << pos.transpose() << "] |J_lin|=" << jac.topRows<3>().norm() << "\n";
  }
  std::cout << "  mean foot pos=[" << (footSum / 4.0).transpose() << "]\n";

  // Mass matrix via CRBA (symmetric; only upper triangle computed by CRBA).
  pinocchio::crba(model, data, q);
  data.M.triangularView<Eigen::StrictlyLower>() = data.M.transpose().triangularView<Eigen::StrictlyLower>();
  std::cout << "  M(0,0)=" << data.M(0, 0) << " M(6,6)=" << data.M(6, 6) << " trace(M)=" << data.M.trace() << "\n";

  // Inverse dynamics at rest: M*0 + g(q) = tau_gravity.
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
  const Eigen::VectorXd a = Eigen::VectorXd::Zero(model.nv);
  const Eigen::VectorXd tauGravity = pinocchio::rnea(model, data, q, v, a);
  std::cout << "  gravity joint torque (tail 12) = [" << tauGravity.tail(12).transpose() << "]\n";
  return 0;
}
