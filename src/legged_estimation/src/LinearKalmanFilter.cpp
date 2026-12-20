//
// Created by qiayuan on 2022/7/24.
// Standalone (ROS-free) adaptation for the MuJoCo sandbox.
//

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include "legged_estimation/LinearKalmanFilter.h"

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>

namespace legged {

KalmanFilterEstimate::KalmanFilterEstimate(PinocchioInterface pinocchioInterface, CentroidalModelInfo info,
                                           const PinocchioEndEffectorKinematics& eeKinematics)
    : StateEstimateBase(std::move(pinocchioInterface), std::move(info), eeKinematics),
      numContacts_(info_.numThreeDofContacts + info_.numSixDofContacts),
      dimContacts_(3 * numContacts_),
      numState_(6 + dimContacts_),
      numObserve_(2 * dimContacts_ + numContacts_) {
  xHat_.setZero(numState_);
  ps_.setZero(dimContacts_);
  vs_.setZero(dimContacts_);
  a_.setIdentity(numState_, numState_);
  b_.setZero(numState_, 3);
  matrix_t c1(3, 6), c2(3, 6);
  c1 << matrix3_t::Identity(), matrix3_t::Zero();
  c2 << matrix3_t::Zero(), matrix3_t::Identity();
  c_.setZero(numObserve_, numState_);
  for (ssize_t i = 0; i < numContacts_; ++i) {
    c_.block(3 * i, 0, 3, 6) = c1;
    c_.block(3 * (numContacts_ + i), 0, 3, 6) = c2;
    c_(2 * dimContacts_ + i, 6 + 3 * i + 2) = 1.0;
  }
  c_.block(0, 6, dimContacts_, dimContacts_) = -matrix_t::Identity(dimContacts_, dimContacts_);

  q_.setIdentity(numState_, numState_);
  p_ = 100. * q_;
  r_.setIdentity(numObserve_, numObserve_);
  feetHeights_.setZero(numContacts_);

  eeKinematics_->setPinocchioInterface(pinocchioInterface_);
}

vector_t KalmanFilterEstimate::update(scalar_t /*time*/, scalar_t period) {
  scalar_t dt = period;
  a_.block(0, 3, 3, 3) = dt * matrix3_t::Identity();
  b_.block(0, 0, 3, 3) = 0.5 * dt * dt * matrix3_t::Identity();
  b_.block(3, 0, 3, 3) = dt * matrix3_t::Identity();
  q_.block(0, 0, 3, 3) = (dt / 20.f) * matrix3_t::Identity();
  q_.block(3, 3, 3, 3) = (dt * 9.81f / 20.f) * matrix3_t::Identity();
  q_.block(6, 6, dimContacts_, dimContacts_) = dt * matrix_t::Identity(dimContacts_, dimContacts_);

  const auto& model = pinocchioInterface_.getModel();
  auto& data = pinocchioInterface_.getData();
  size_t actuatedDofNum = info_.actuatedDofNum;

  vector_t qPino(info_.generalizedCoordinatesNum);
  vector_t vPino(info_.generalizedCoordinatesNum);
  qPino.setZero();
  qPino.segment<3>(3) = rbdState_.head<3>();  // Only set orientation, let position in origin.
  qPino.tail(actuatedDofNum) = rbdState_.segment(6, actuatedDofNum);

  vPino.setZero();
  vPino.segment<3>(3) = getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(
      qPino.segment<3>(3),
      rbdState_.segment<3>(info_.generalizedCoordinatesNum));  // Only set angular velocity, let linear velocity be zero
  vPino.tail(actuatedDofNum) = rbdState_.segment(6 + info_.generalizedCoordinatesNum, actuatedDofNum);

  pinocchio::forwardKinematics(model, data, qPino, vPino);
  pinocchio::updateFramePlacements(model, data);

  const auto eePos = eeKinematics_->getPosition(vector_t());
  const auto eeVel = eeKinematics_->getVelocity(vector_t(), vector_t());

  matrix_t q = matrix_t::Identity(numState_, numState_);
  q.block(0, 0, 3, 3) = q_.block(0, 0, 3, 3) * imuProcessNoisePosition_;
  q.block(3, 3, 3, 3) = q_.block(3, 3, 3, 3) * imuProcessNoiseVelocity_;
  q.block(6, 6, dimContacts_, dimContacts_) = q_.block(6, 6, dimContacts_, dimContacts_) * footProcessNoisePosition_;

  matrix_t r = matrix_t::Identity(numObserve_, numObserve_);
  r.block(0, 0, dimContacts_, dimContacts_) = r_.block(0, 0, dimContacts_, dimContacts_) * footSensorNoisePosition_;
  r.block(dimContacts_, dimContacts_, dimContacts_, dimContacts_) =
      r_.block(dimContacts_, dimContacts_, dimContacts_, dimContacts_) * footSensorNoiseVelocity_;
  r.block(2 * dimContacts_, 2 * dimContacts_, numContacts_, numContacts_) =
      r_.block(2 * dimContacts_, 2 * dimContacts_, numContacts_, numContacts_) * footHeightSensorNoise_;

  for (int i = 0; i < numContacts_; i++) {
    int i1 = 3 * i;

    int qIndex = 6 + i1;
    int rIndex1 = i1;
    int rIndex2 = dimContacts_ + i1;
    int rIndex3 = 2 * dimContacts_ + i;
    bool isContact = contactFlag_[i];

    scalar_t high_suspect_number(100);
    q.block(qIndex, qIndex, 3, 3) = (isContact ? 1. : high_suspect_number) * q.block(qIndex, qIndex, 3, 3);
    r.block(rIndex1, rIndex1, 3, 3) = (isContact ? 1. : high_suspect_number) * r.block(rIndex1, rIndex1, 3, 3);
    r.block(rIndex2, rIndex2, 3, 3) = (isContact ? 1. : high_suspect_number) * r.block(rIndex2, rIndex2, 3, 3);
    r(rIndex3, rIndex3) = (isContact ? 1. : high_suspect_number) * r(rIndex3, rIndex3);

    ps_.segment(3 * i, 3) = -eePos[i];
    ps_.segment(3 * i, 3)[2] += footRadius_;
    vs_.segment(3 * i, 3) = -eeVel[i];
  }

  vector3_t g(0, 0, -9.81);
  vector3_t accel = getRotationMatrixFromZyxEulerAngles(quatToZyx(quat_)) * linearAccelLocal_ + g;

  vector_t y(numObserve_);
  y << ps_, vs_, feetHeights_;
  xHat_ = a_ * xHat_ + b_ * accel;
  matrix_t at = a_.transpose();
  matrix_t pm = a_ * p_ * at + q;
  matrix_t cT = c_.transpose();
  matrix_t yModel = c_ * xHat_;
  matrix_t ey = y - yModel;
  matrix_t s = c_ * pm * cT + r;

  vector_t sEy = s.lu().solve(ey);
  xHat_ += pm * cT * sEy;

  matrix_t sC = s.lu().solve(c_);
  p_ = (matrix_t::Identity(numState_, numState_) - pm * cT * sC) * pm;

  matrix_t pt = p_.transpose();
  p_ = (p_ + pt) / 2.0;

  updateLinear(xHat_.segment<3>(0), xHat_.segment<3>(3));

  return rbdState_;
}

void KalmanFilterEstimate::updatePositionEstimate(const vector3_t& position) {
  xHat_.segment<3>(0) = position;
  const auto& model = pinocchioInterface_.getModel();
  auto& data = pinocchioInterface_.getData();

  vector_t qPino(info_.generalizedCoordinatesNum);
  qPino.head<3>() = position;
  qPino.segment<3>(3) = rbdState_.head<3>();
  qPino.tail(info_.actuatedDofNum) = rbdState_.segment(6, info_.actuatedDofNum);
  pinocchio::forwardKinematics(model, data, qPino);
  pinocchio::updateFramePlacements(model, data);

  const auto eePos = eeKinematics_->getPosition(vector_t());
  for (size_t i = 0; i < numContacts_; ++i) {
    xHat_.segment<3>(6 + i * 3) = eePos[i];
    xHat_(6 + i * 3 + 2) -= footRadius_;
    if (contactFlag_[i]) {
      feetHeights_[i] = xHat_(6 + i * 3 + 2);
    }
  }
}

void KalmanFilterEstimate::loadSettings(const std::string& taskFile, bool verbose) {
  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  std::string prefix = "kalmanFilter.";
  if (verbose) {
    std::cerr << "\n #### Kalman Filter Noise:";
    std::cerr << "\n #### =============================================================================\n";
  }

  loadData::loadPtreeValue(pt, footRadius_, prefix + "footRadius", verbose);
  loadData::loadPtreeValue(pt, imuProcessNoisePosition_, prefix + "imuProcessNoisePosition", verbose);
  loadData::loadPtreeValue(pt, imuProcessNoiseVelocity_, prefix + "imuProcessNoiseVelocity", verbose);
  loadData::loadPtreeValue(pt, footProcessNoisePosition_, prefix + "footProcessNoisePosition", verbose);
  loadData::loadPtreeValue(pt, footSensorNoisePosition_, prefix + "footSensorNoisePosition", verbose);
  loadData::loadPtreeValue(pt, footSensorNoiseVelocity_, prefix + "footSensorNoiseVelocity", verbose);
  loadData::loadPtreeValue(pt, footHeightSensorNoise_, prefix + "footHeightSensorNoise", verbose);
}

}  // namespace legged
