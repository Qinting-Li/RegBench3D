#include "metrics/degeneracy_metrics.hpp"

#include <gtest/gtest.h>

using namespace registration_lab;

namespace {

PointCloud makePlanarCloud() {
    PointCloud cloud;
    for (int x = -5; x <= 5; ++x) {
        for (int y = -5; y <= 5; ++y) {
            PointXYZRGBN p;
            p.position = Eigen::Vector3d(x, y, 0.0);
            cloud.push_back(p);
        }
    }
    return cloud;
}

PointCloud makeLineCloud() {
    PointCloud cloud;
    for (int x = -30; x <= 30; ++x) {
        PointXYZRGBN p;
        p.position = Eigen::Vector3d(x, 0.0, 0.0);
        cloud.push_back(p);
    }
    return cloud;
}

PointCloud makeFull3DCloud() {
    PointCloud cloud;
    for (int x = -2; x <= 2; ++x) {
        for (int y = -2; y <= 2; ++y) {
            for (int z = -2; z <= 2; ++z) {
                PointXYZRGBN p;
                p.position = Eigen::Vector3d(x, y, z);
                cloud.push_back(p);
            }
        }
    }
    return cloud;
}

}  // namespace

TEST(DegeneracyMetrics, ClassifiesPlanarGeometry) {
    const auto info = analyzePointCloudDegeneracy(makePlanarCloud());
    EXPECT_EQ(info.geometry_class, "planar");
    EXPECT_LT(info.planar_ratio, 1e-8);
    EXPECT_GT(info.degeneracy_score, 0.5);
}

TEST(DegeneracyMetrics, ClassifiesLineLikeGeometry) {
    const auto info = analyzePointCloudDegeneracy(makeLineCloud());
    EXPECT_EQ(info.geometry_class, "linear");
    EXPECT_LT(info.linear_ratio, 1e-8);
    EXPECT_GT(info.degeneracy_score, 0.5);
}

TEST(DegeneracyMetrics, ClassifiesFull3DGeometry) {
    const auto info = analyzePointCloudDegeneracy(makeFull3DCloud());
    EXPECT_EQ(info.geometry_class, "full_3d");
    EXPECT_NEAR(info.linear_ratio, 1.0, 1e-12);
    EXPECT_NEAR(info.planar_ratio, 1.0, 1e-12);
    EXPECT_LT(info.degeneracy_score, 0.1);
}

TEST(DegeneracyMetrics, ClassifiesSparseGeometry) {
    PointCloud cloud;
    const auto info = analyzePointCloudDegeneracy(cloud);
    EXPECT_EQ(info.geometry_class, "sparse");
    EXPECT_EQ(info.degeneracy_score, 1.0);
}
