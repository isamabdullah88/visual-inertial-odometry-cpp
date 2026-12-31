#pragma once

#include <Eigen/Geometry>

namespace msckf::math {
    inline Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
        Eigen::Matrix3d S;

        S << 0.0, -v.z(), v.y(),
            v.z(), 0.0, -v.x(),
            -v.y(), v.x(), 0.0;

        return S;
    }
}