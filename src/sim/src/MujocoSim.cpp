#include "sim/MujocoSim.h"

#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace legged {

MujocoSim::MujocoSim(const std::string& xmlFile, const std::vector<std::string>& jointNames, double baseHeight)
    : baseHeight_(baseHeight) {
  char err[1000] = "";
  model_ = mj_loadXML(xmlFile.c_str(), nullptr, err, sizeof(err));
  if (!model_) {
    throw std::runtime_error(std::string("Failed to load MJCF: ") + err);
  }
  data_ = mj_makeData(model_);

  for (const auto& name : jointNames) {
    int jid = mj_name2id(model_, mjOBJ_JOINT, name.c_str());
    if (jid < 0) {
      throw std::runtime_error("Joint not found in MJCF: " + name);
    }
    jointQposAdr_.push_back(model_->jnt_qposadr[jid]);
    jointDofAdr_.push_back(model_->jnt_dofadr[jid]);
    int aid = mj_name2id(model_, mjOBJ_ACTUATOR, (name + "_motor").c_str());
    if (aid < 0) {
      throw std::runtime_error("Actuator not found in MJCF: " + name + "_motor");
    }
    actuatorIds_.push_back(aid);
  }

  auto sensorAdr = [&](const char* name) -> int {
    int sid = mj_name2id(model_, mjOBJ_SENSOR, name);
    if (sid < 0) {
      throw std::runtime_error(std::string("Sensor not found in MJCF: ") + name);
    }
    return model_->sensor_adr[sid];
  };
  quatSensorAdr_ = sensorAdr("imu_quat");
  gyroSensorAdr_ = sensorAdr("imu_gyro");
  accSensorAdr_ = sensorAdr("imu_acc");

  // Foot collision geoms are named <footName>_collision_<idx> by tools/urdf2mjcf.py
  for (const auto& footName : {"LF_FOOT", "LH_FOOT", "RF_FOOT", "RH_FOOT"}) {
    std::string prefix = std::string(footName) + "_collision";
    int found = -1;
    for (int gid = 0; gid < model_->ngeom; ++gid) {
      const char* gname = mj_id2name(model_, mjOBJ_GEOM, gid);
      if (gname && std::strncmp(gname, prefix.c_str(), prefix.size()) == 0) {
        found = gid;
        break;
      }
    }
    footGeomIds_.push_back(found);
  }
}

MujocoSim::~MujocoSim() {
  if (data_) {
    mj_deleteData(data_);
  }
  if (model_) {
    mj_deleteModel(model_);
  }
}

void MujocoSim::reset(const Eigen::VectorXd& defaultJointAngles) {
  mj_resetData(model_, data_);
  data_->qpos[0] = 0;
  data_->qpos[1] = 0;
  data_->qpos[2] = baseHeight_;
  data_->qpos[3] = 1;  // qw
  data_->qpos[4] = 0;
  data_->qpos[5] = 0;
  data_->qpos[6] = 0;
  for (size_t i = 0; i < jointQposAdr_.size(); ++i) {
    data_->qpos[jointQposAdr_[i]] = defaultJointAngles(i);
  }
  mj_forward(model_, data_);
}

Eigen::VectorXd MujocoSim::jointPositions() const {
  Eigen::VectorXd q(jointQposAdr_.size());
  for (size_t i = 0; i < jointQposAdr_.size(); ++i) {
    q(i) = data_->qpos[jointQposAdr_[i]];
  }
  return q;
}

Eigen::VectorXd MujocoSim::jointVelocities() const {
  Eigen::VectorXd dq(jointDofAdr_.size());
  for (size_t i = 0; i < jointDofAdr_.size(); ++i) {
    dq(i) = data_->qvel[jointDofAdr_[i]];
  }
  return dq;
}

Eigen::Quaterniond MujocoSim::baseOrientation() const {
  // MuJoCo free joint quaternion is (w, x, y, z)
  return Eigen::Quaterniond(data_->qpos[3], data_->qpos[4], data_->qpos[5], data_->qpos[6]).normalized();
}

Eigen::Vector3d MujocoSim::basePosition() const {
  return Eigen::Vector3d(data_->qpos[0], data_->qpos[1], data_->qpos[2]);
}

Eigen::Vector3d MujocoSim::baseLinearVelocity() const {
  // MuJoCo free joint linear velocity is expressed in the world frame.
  return Eigen::Vector3d(data_->qvel[0], data_->qvel[1], data_->qvel[2]);
}

ImuData MujocoSim::imu() const {
  ImuData out;
  out.orientation = baseOrientation();
  // sensors: gyro and accelerometer are in the site (body) frame
  out.angularVelocity = Eigen::Vector3d(data_->sensordata[gyroSensorAdr_], data_->sensordata[gyroSensorAdr_ + 1],
                                        data_->sensordata[gyroSensorAdr_ + 2]);
  out.linearAcceleration = Eigen::Vector3d(data_->sensordata[accSensorAdr_], data_->sensordata[accSensorAdr_ + 1],
                                           data_->sensordata[accSensorAdr_ + 2]);
  return out;
}

std::vector<bool> MujocoSim::contacts(const std::vector<std::string>& /*footNames*/) const {
  std::vector<bool> contact(footGeomIds_.size(), false);
  for (int c = 0; c < data_->ncon; ++c) {
    const mjContact& con = data_->contact[c];
    mjtNum force[6];
    mj_contactForce(model_, data_, c, force);
    if (force[0] < 0.5) {
      continue;  // ignore candidate contacts with negligible normal force
    }
    for (size_t f = 0; f < footGeomIds_.size(); ++f) {
      if (footGeomIds_[f] < 0) {
        continue;
      }
      if (con.geom1 == footGeomIds_[f] || con.geom2 == footGeomIds_[f]) {
        contact[f] = true;
      }
    }
  }
  return contact;
}

void MujocoSim::setJointTorques(const Eigen::VectorXd& tau) {
  for (size_t i = 0; i < actuatorIds_.size(); ++i) {
    data_->ctrl[actuatorIds_[i]] = tau(i);
  }
}

void MujocoSim::step() {
  mj_step(model_, data_);
}

double MujocoSim::timestep() const {
  return model_->opt.timestep;
}

}  // namespace legged
