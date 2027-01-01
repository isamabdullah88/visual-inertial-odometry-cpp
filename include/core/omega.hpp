
#pragma once

#include <Eigen/Dense>
#include "math/math.hpp"

namespace msckf::core {

class Omega {
public:
    Omega() : omega_(0.0, 0.0, 0.0) {}

    explicit Omega(const Eigen::Vector3d& omega) : omega_(omega) {}

    static Omega Identity() { return Omega(0.0, 0.0, 0.0); }

    Eigen::Matrix4d ohm() const;

    void addBias(const Eigen::Vector3d& bias);

    double wx() { return omega_.x(); }
    double wy() { return omega_.y(); }
    double wz() { return omega_.z(); }

private:
    Omega(double x, double y, double z) : omega_(x, y, z) {};
    Eigen::Vector3d omega_;
};


inline Eigen::Matrix4d Omega::ohm() const {
    Eigen::Matrix4d M = Eigen::Matrix4d::Zero();
    M.block<3, 3>(0, 0) = -skew(omega_);
    M.block<1, 3>(3, 0) = -omega_;
    M.block<3, 1>(0, 3) = omega_;

    return M;
}

inline void Omega::addBias(const Eigen::Vector3d bias) {
    omega_ += bias;
}

}