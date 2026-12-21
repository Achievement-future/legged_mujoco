// Direct coal (hpp-fcl successor) self-collision query via OCS2 PinocchioGeometryInterface.
// Prints minimum distances for the same 8 collision link pairs configured in task.info.
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_self_collision/PinocchioGeometryInterface.h>

#include <Eigen/Dense>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

int main() {
  const std::string projectDir = LEGGED_MUJOCO_SOURCE_DIR;
  const std::string urdfFile = projectDir + "/config/assets/a1.urdf";
  const std::string refFile = projectDir + "/config/a1/reference.info";
  const std::vector<std::string> jointNames{"LF_HAA", "LF_HFE", "LF_KFE", "LH_HAA", "LH_HFE", "LH_KFE",
                                             "RF_HAA", "RF_HFE", "RF_KFE", "RH_HAA", "RH_HFE", "RH_KFE"};

  ocs2::PinocchioInterface pinocchio = ocs2::centroidal_model::createPinocchioInterface(urdfFile, jointNames);
  const auto& model = pinocchio.getModel();
  auto& data = pinocchio.getData();

  Eigen::VectorXd q = Eigen::VectorXd::Zero(model.nq);
  q.head<3>() = Eigen::Vector3d(0.0, 0.0, 0.3208);
  Eigen::VectorXd defaultJoints = Eigen::VectorXd::Zero(12);
  ocs2::loadData::loadEigenMatrix(refFile, "defaultJointState", defaultJoints);
  q.tail(12) = defaultJoints;

  pinocchio::forwardKinematics(model, data, q);
  pinocchio::updateFramePlacements(model, data);

  const std::vector<std::pair<std::string, std::string>> pairs{{"LF_calf", "RF_calf"}, {"LH_calf", "RH_calf"},
                                                               {"LF_calf", "LH_calf"}, {"RF_calf", "RH_calf"},
                                                               {"LF_FOOT", "RF_FOOT"}, {"LH_FOOT", "RH_FOOT"},
                                                               {"LF_FOOT", "LH_FOOT"}, {"RF_FOOT", "RH_FOOT"}};
  ocs2::PinocchioGeometryInterface geometry(pinocchio, urdfFile, pairs);
  const auto distances = geometry.computeDistances(pinocchio);
  std::cout << "coal/hpp-fcl self-collision pairs: " << geometry.getNumCollisionPairs() << "\n";
  for (size_t i = 0; i < distances.size() && i < pairs.size(); ++i) {
    std::cout << "  " << pairs[i].first << " <-> " << pairs[i].second
              << ": min_distance=" << distances[i].min_distance << "\n";
  }
  return 0;
}
