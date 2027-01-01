
#pragma once
#include <Eigen/Dense>

using namespace msckf::core {
  struct AngularVelocity {
    Eigen::Vector3d value = Eigen::Vector3d::Zero();
    AngularVelocity() = default;
    explicit AngularVelocity(const Eigen::Vector3d& v) : value(v) {}
    AngularVelocity(double x, double y, double z) : value(x, y, z) {}
  };

  struct LinearAcceleration {
    Eigen::Vector3d value = Eigen::Vector3d::Zero();
    LinearAcceleration() = default;
    explicit LinearAcceleration(const Eigen::Vector3d& a) : value(a) {}
    LinearAcceleration(double x, double y, double z) : value(x, y, z) {}
  };

  struct ImuMeasurement {
    double timestamp = 0.0;
    AngularVelocity angvel = AngularVelocity();
    LinearAcceleration linacc = LinearAcceleration();
  };
}