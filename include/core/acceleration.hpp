
#pragma once
#include "quaternion.hpp"

#include <Eigen/Dense>

namespace msckf::core {

class Acceleration {
 public:
  Acceleration() = default;

  explicit Acceleration(const Eigen::Vector3d& acc);

  [[nodiscard]] Acceleration getGravityGlobal() const;

  void addBias(const Eigen::Vector3d& bias);

  [[nodiscard]] Acceleration accGlobal(const Quaternion& q) const;

  double ax() { return acc_.x(); }
  double ay() { return acc_.y(); }
  double az() { return acc_.z(); }

 private:
  Acceleration(double x, double y, double z) : acc_(x, y, z) {};
  Eigen::Vector3d acc_ = Eigen::Vector3d::Zero();
};

inline Acceleration Acceleration::getGravityGlobal() const {
  return {0.0, 0.0, -9.81};
}

inline void Acceleration::addBias(const Eigen::Vector3d& bias) {
  acc_ += bias;
}

inline Acceleration Acceleration::accGlobal(const Quaternion& q) const {
  return Acceleration(q.toRotationMatrix().transpose() * acc_ + getGravityGlobal().acc_);
}

}  // namespace msckf::core