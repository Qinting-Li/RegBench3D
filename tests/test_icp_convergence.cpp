#include "metrics/registration_metrics.hpp"
#include "registration/icp_point_to_point.hpp"
#include "utils/transform_utils.hpp"

#include <gtest/gtest.h>
#include <random>
#include <sstream>

using namespace registration_lab;

namespace {

PointCloud makeAsymmetricCloud() {
    PointCloud cloud;
    for (int i = 0; i < 180; ++i) {
        PointXYZRGBN p;
        const double a = static_cast<double>(i) * 0.173;
        p.position = Eigen::Vector3d(std::sin(a) + 0.01 * i,
                                     std::cos(0.7 * a) + 0.002 * i * i,
                                     std::sin(1.3 * a) + 0.003 * i);
        cloud.push_back(p);
    }
    return cloud;
}

Eigen::Matrix4d randomSmallTransform(std::mt19937& rng) {
    std::uniform_real_distribution<double> t(-0.25, 0.25);
    std::uniform_real_distribution<double> r(-0.12, 0.12);
    return makeTransform(t(rng), t(rng), t(rng), r(rng), r(rng), r(rng));
}

}  // namespace

TEST(PointToPointICP, IdentityAlignmentHasNearZeroPoseError) {
    const PointCloud cloud = makeAsymmetricCloud();
    RegistrationConfig cfg;
    cfg.max_correspondence_distance = 0.5;
    cfg.max_iterations = 30;
    PointToPointICP icp(cfg);

    const auto result = icp.align(cloud, cloud, Eigen::Matrix4d::Identity());
    const auto metrics = evaluateRegistration(result, Eigen::Matrix4d::Identity());
    EXPECT_TRUE(result.converged) << result.failure_reason;
    EXPECT_LT(metrics.rotation_error_deg, 1e-8);
    EXPECT_LT(metrics.translation_error_m, 1e-8);
}

TEST(PointToPointICP, RecoversSmallKnownPerturbation) {
    const PointCloud target = makeAsymmetricCloud();
    const Eigen::Matrix4d gt = makeTransform(0.1, -0.08, 0.04, 0.03, -0.02, 0.05);
    const PointCloud source = transformPointCloud(target, gt.inverse());
    RegistrationConfig cfg;
    cfg.max_correspondence_distance = 0.8;
    cfg.max_iterations = 60;
    PointToPointICP icp(cfg);

    const auto result = icp.align(source, target, Eigen::Matrix4d::Identity());
    const auto metrics = evaluateRegistration(result, gt);
    EXPECT_TRUE(result.converged) << result.failure_reason;
    EXPECT_LT(metrics.rotation_error_deg, 0.2);
    EXPECT_LT(metrics.translation_error_m, 0.01);
}

TEST(PointToPointICP, HandlesEmptyAndTooSmallClouds) {
    RegistrationConfig cfg;
    PointToPointICP icp(cfg);
    PointCloud empty;
    PointCloud small(2);

    const auto empty_result = icp.align(empty, empty, Eigen::Matrix4d::Identity());
    EXPECT_FALSE(empty_result.converged);
    EXPECT_EQ(empty_result.failure_reason, "insufficient_points");

    const auto small_result = icp.align(small, small, Eigen::Matrix4d::Identity());
    EXPECT_FALSE(small_result.converged);
    EXPECT_EQ(small_result.failure_reason, "insufficient_points");
}

TEST(PointToPointICP, RandomizedCleanRegressionFixedSeeds) {
    const PointCloud target = makeAsymmetricCloud();
    for (int seed = 1; seed <= 8; ++seed) {
        std::mt19937 rng(seed);
        const Eigen::Matrix4d gt = randomSmallTransform(rng);
        const PointCloud source = transformPointCloud(target, gt.inverse());

        RegistrationConfig cfg;
        cfg.max_correspondence_distance = 0.9;
        cfg.max_iterations = 80;
        PointToPointICP icp(cfg);
        const auto result = icp.align(source, target, Eigen::Matrix4d::Identity());
        const auto metrics = evaluateRegistration(result, gt);

        std::ostringstream context;
        context << "seed=" << seed << " scenario=random_clean method=point_to_point_icp failure="
                << result.failure_reason;
        EXPECT_TRUE(result.converged) << context.str();
        EXPECT_LT(metrics.rotation_error_deg, 0.5) << context.str();
        EXPECT_LT(metrics.translation_error_m, 0.02) << context.str();
    }
}
