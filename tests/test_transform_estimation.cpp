#include "registration/icp_point_to_point.hpp"
#include "utils/transform_utils.hpp"

#include <gtest/gtest.h>
#include <vector>

using namespace registration_lab;

TEST(TransformEstimation, RecoversKnownRigidTransform) {
    std::vector<Eigen::Vector3d> src = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}
    };
    const Eigen::Matrix4d gt = makeTransform(0.3, -0.2, 0.1, 0.02, -0.03, 0.1);
    std::vector<Eigen::Vector3d> dst;
    for (const auto& p : src) {
        dst.push_back(gt.block<3, 3>(0, 0) * p + gt.block<3, 1>(0, 3));
    }

    const Eigen::Matrix4d estimated = estimateRigidTransformSVD(src, dst);
    EXPECT_LT((estimated - gt).norm(), 1e-9);
}

