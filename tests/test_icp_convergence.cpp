#include "registration/icp_point_to_point.hpp"
#include "utils/transform_utils.hpp"

#include <gtest/gtest.h>

using namespace registration_lab;

TEST(PointToPointICP, ConvergesOnSmallSyntheticCloud) {
    PointCloud target;
    for (int x = -2; x <= 2; ++x) {
        for (int y = -2; y <= 2; ++y) {
            for (int z = -1; z <= 1; ++z) {
                PointXYZRGBN p;
                p.position = Eigen::Vector3d(x, y, z);
                target.push_back(p);
            }
        }
    }
    const Eigen::Matrix4d gt = makeTransform(0.2, -0.1, 0.05, 0.0, 0.0, 0.05);
    const PointCloud source = transformPointCloud(target, gt.inverse());

    RegistrationConfig cfg;
    cfg.max_correspondence_distance = 1.0;
    cfg.max_iterations = 40;
    PointToPointICP icp(cfg);
    const auto result = icp.align(source, target, Eigen::Matrix4d::Identity());

    EXPECT_TRUE(result.converged);
    EXPECT_LT((result.transformation - gt).norm(), 1e-2);
}

