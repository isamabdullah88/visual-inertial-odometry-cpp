
#pragma once
#include <Eigen/Dense>
#include "math/math.hpp"
#include "core/quaternion.hpp"

namespace msckf::core {

class Acceleration {
public:
    Acceleration() : acc_(0.0, 0.0, 0.0) {}

    explicit Acceleration(const Eigen::Vector3d& acc);

    Acceleration getGravity() const;

    void addBias(const Eigen::Vector3d& bias);

    Acceleration acc_Global(const Quaternion& q) const;

    double ax() { return acc_.x(); }
    double ay() { return acc_.y(); }
    double az() { return acc_.z(); }

private:
    Acceleration(double x, double y, double z) : acc_(x, y, z) {};
    Eigen::Vector3d acc_;
};

inline Acceleration Acceleration::getGravity() const {
    return Acceleration(0.0, 0.0, -9.81);
}

inline void Acceleration::addBias(const Eigen::Vector3d bias) {
    acc_ += bias;
}

inline Acceleration Acceleration::acc_Global(const Quaternion& q) const {
    return q.rotationMatrix().transpose() * acc_ + getGravity().acc_;
}

}