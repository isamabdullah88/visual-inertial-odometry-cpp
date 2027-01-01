
#pragma once
#include <Eigen/Dense>

namespace msckf::core {

class Position {
public:
    Position() : pos_(0.0, 0.0, 0.0) {}

    explicit Position(const Eigen::Vector3d& pos);

    void addBias(const Eigen::Vector3d& bias);

    double px() { return pos_.x(); }
    double py() { return pos_.y(); }
    double pz() { return pos_.z(); }

private:
    Position(double x, double y, double z) : pos_(x, y, z) {};
    Eigen::Vector3d pos_;
};

inline void Position::addBias(const Eigen::Vector3d bias) {
    pos_ += bias;
}

}