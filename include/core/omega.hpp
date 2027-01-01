
#pragma once

#include "math/math.hpp"

#include <Eigen/Dense>

namespace msckf::core {

class Omega {
 public:
  Omega() = default;

  explicit Omega(const Eigen::Vector3d& omega);

  static Omega identity() { return {0.0, 0.0, 0.0}; }

  [[nodiscard]] Eigen::Matrix4d ohm() const;

  void addBias(const Eigen::Vector3d& bias);

  [[nodiscard]] double norm() const;

  [[nodiscard]] double wx() const { return omega_.x(); }
  [[nodiscard]] double wy() const { return omega_.y(); }
  [[nodiscard]] double wz() const { return omega_.z(); }

  [[nodiscard]] Eigen::Vector3d column() const { return omega_; }

 private:
  Omega(double x, double y, double z) : omega_(x, y, z) {};
  Eigen::Vector3d omega_ = Eigen::Vector3d::Zero();
};

inline Eigen::Matrix4d Omega::ohm() const {
  Eigen::Matrix4d m = Eigen::Matrix4d::Zero();
  m.block<3, 3>(0, 0) = -math::skew(omega_);
  m.block<1, 3>(3, 0) = -omega_;
  m.block<3, 1>(0, 3) = omega_;

  return m;
}

inline void Omega::addBias(const Eigen::Vector3d& bias) {
  omega_ += bias;
}

inline double Omega::norm() const {
  return omega_.norm();
}

}  // namespace msckf::core