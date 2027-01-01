
#pragma once
#include <Eigen/Dense>

namespace msckf::core {

class Velocity {
public:
    Velocity() : vel_(0.0, 0.0, 0.0) {}

    explicit Velocity(const Eigen::Vector3d& vel);

    void addBias(const Eigen::Vector3d& bias);

    double vx() { return vel_.x(); }
    double vy() { return vel_.y(); }
    double vz() { return vel_.z(); }

private:
    Velocity(double x, double y, double z);
    Eigen::Vector3d vel_;
};

inline void Velocity::addBias(const Eigen::Vector3d bias) {
    vel_ += bias;
}

}