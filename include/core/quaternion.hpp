
#pragma once

#include "omega.hpp"

#include <Eigen/Dense>

#include <cmath>

namespace msckf::core {

class Quaternion {
 public:
  Quaternion() = default;

  // Static Named Factory Methods
  static Quaternion identity() { return {0.0, 0.0, 0.0, 1.0}; }
  static Quaternion fromXYZW(double x, double y, double z, double w) { return {x, y, z, w}; }

  Quaternion operator*(const Quaternion& rhs) const;

  [[nodiscard]] Quaternion conjugate() const;

  [[nodiscard]] Eigen::Matrix3d toRotationMatrix() const;

  [[nodiscard]] Eigen::Vector4d vector() const { return q_; }

  [[nodiscard]] double x() const { return q_.x(); }
  [[nodiscard]] double z() const { return q_.z(); }
  [[nodiscard]] double y() const { return q_.y(); }
  [[nodiscard]] double w() const { return q_.w(); }

  void propagate(double dt, const Omega& omega);

 private:
  Quaternion(double x, double y, double z, double w);

  Eigen::Vector4d q_ = Eigen::Vector4d::Zero();
};

inline Quaternion::Quaternion(double x, double y, double z, double w) : q_(x, y, z, w) {
  q_.normalize();
}

inline Quaternion Quaternion::operator*(const Quaternion& rhs) const {
  double qx, qy, qz, qw;
  qx = w() * rhs.x() + x() * rhs.w() - y() * rhs.z() + z() * rhs.y();
  qy = w() * rhs.y() + y() * rhs.w() - z() * rhs.x() + x() * rhs.z();
  qz = w() * rhs.z() + z() * rhs.w() - x() * rhs.y() + y() * rhs.x();
  qw = w() * rhs.w() - x() * rhs.x() - y() * rhs.y() - z() * rhs.z();

  return Quaternion().fromXYZW(qx, qy, qz, qw);
}

inline Quaternion Quaternion::conjugate() const {
  return {-x(), -y(), -z(), w()};
}

inline Eigen::Matrix3d Quaternion::toRotationMatrix() const {
  Eigen::Vector3d qv = q_.head<3>();
  return (2 * w() * w() - 1) * Eigen::Matrix3d::Identity() - 2 * w() * math::skew(qv) +
         2 * (qv * qv.transpose());
}

inline void Quaternion::propagate(double dt, const Omega& omega) {
  Eigen::Vector4d delquat = Eigen::Vector4d::Zero();
  double onorm = omega.norm();

  if (onorm < 1.0e-9) {
    delquat.head<3>(0) = 0.5 * omega.column() * dt;
    delquat(3) = 1.0;
  } else {
    double theta = dt * onorm;

    delquat.head<3>(0) = omega.column() * (1.0 / onorm) * std::sin(theta / 2.0);
    delquat(3) = std::cos(theta / 2.0);
  }

  *this = Quaternion(delquat.x(), delquat.y(), delquat.z(), delquat.w()) * (*this);
}

}  // namespace msckf::core