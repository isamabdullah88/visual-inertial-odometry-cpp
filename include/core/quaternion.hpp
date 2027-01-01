
#pragma once
#include <Eigen/Dense>

namespace msckf::core {

class Quaternion {
public:
    Quaternion() : q_(0.0, 0.0, 0.0, 1.0) {}

    explicit Quaternion(const Eigen::Vector4d& q);

    // Static Named Factory Methods
    static Quaternion Identity() { return Quaternion(0.0, 0.0, 0.0, 1.0); }
    static Quaternion fromXYZW(double x, double y, double z, double w) { return Quaternion(x, y, z, w); }

    Quaternion operator*(const Quaternion rhs) const;

    Quaternion conjugate() const;

    Eigen::Matrix3d toRotationMatrix() const;

    void normalize();

    const Eigen::Vector4d coeffs() const { return q_; }

    void propagate(double dt, const Omega& omega);

    double x() { return q_.x(); }
    double y() { return q_.y(); }
    double z() { return q_.z(); }
    double w() { return q_.w(); }

private:
    Quaternion(double x, double y, double z, double w) : q_(x, y, z, w) {};

    Eigen::Vector4d q_;

};

inline Quaternion Quaternion::operator*(const Quaternion rhs) const {
    double qx, qy, qz, qw;
    qx = w() * rhs.x() + x() * rhs.w() - y() * rhs.z() + z() * rhs.y();
    qy = w() * rhs.y() + y() * rhs.w() - z() * rhs.x() + x() * rhs.z();
    qz = w() * rhs.z() + z() * rhs.w() - x() * rhs.y() + y() * rhs.x();
    qw = w() * rhs.w() - x() * rhs.x() - y() * rhs.y() - z() * rhs.z();

    return Quaternion(qx, qy, qz, qw);
}

inline Quaternion Quaternion::conjugate() const {
    return Quaternion(-x(), -y(), -z(), w());
}

inline Eigen::Matrix3d Quaternion::toRotationMatrix() const {
    Eigen::Vector3d qv = q_.head<3>();
    return (2 * w()*w() - 1)*Eigen::Identity(3) -2*w()*skew(qv) + 2*(qv*qv.transpose());
}

inline void Quaternion::normalize() {
    q_.normalize();
}

}