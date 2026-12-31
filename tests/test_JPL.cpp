
#include <gtest/gtest.h>

#include "math/JPL_math.hpp"

TEST(JPLMathTest, SkewMatchesCrossProduct) {
    Eigen::Vector3d a(1.0, -2.5, 3.2);
    Eigen::Vector3d b(-0.5, 1.8, -0.7);

    Eigen::Vector3d via_skew = msckf::math::skew(a) * b;
    Eigen::Vector3d via_cross = a.cross(b);

    EXPECT_TRUE(via_skew.isApprox(via_cross, 1e-12));
}