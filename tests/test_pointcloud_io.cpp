#include "utils/pointcloud_io.hpp"

#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>

using namespace registration_lab;

namespace {

std::filesystem::path testDir() {
    const auto dir = std::filesystem::temp_directory_path() / "registration_lab_io_tests";
    std::filesystem::create_directories(dir);
    return dir;
}

}  // namespace

TEST(PointCloudIo, LoadsKittiBinWithIntensity) {
    const auto path = testDir() / "sample.bin";
    std::ofstream out(path, std::ios::binary);
    const std::array<float, 8> values = {1.0f, 2.0f, 3.0f, 0.4f, -1.0f, 0.5f, 2.5f, 0.9f};
    out.write(reinterpret_cast<const char*>(values.data()), sizeof(float) * values.size());
    out.close();

    const auto cloud = loadPointCloud(path.string());
    ASSERT_EQ(cloud.size(), 2u);
    EXPECT_EQ(pointCloudFileFormat(path.string()), PointCloudFileFormat::KittiBin);
    EXPECT_NEAR(cloud[0].position.x(), 1.0, 1e-6);
    EXPECT_NEAR(cloud[0].position.y(), 2.0, 1e-6);
    EXPECT_NEAR(cloud[0].position.z(), 3.0, 1e-6);
    EXPECT_TRUE(cloud[0].has_intensity);
    EXPECT_NEAR(cloud[0].intensity, 0.4, 1e-6);
}

TEST(PointCloudIo, LoadsAsciiPcd) {
    const auto path = testDir() / "sample.pcd";
    std::ofstream out(path);
    out << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n";
    out << "TYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n";
    out << "0 1 2\n3 4 5\n";
    out.close();

    const auto cloud = loadPointCloud(path.string());
    ASSERT_EQ(cloud.size(), 2u);
    EXPECT_EQ(pointCloudFileFormat(path.string()), PointCloudFileFormat::Pcd);
    EXPECT_NEAR(cloud[1].position.x(), 3.0, 1e-6);
    EXPECT_NEAR(cloud[1].position.y(), 4.0, 1e-6);
    EXPECT_NEAR(cloud[1].position.z(), 5.0, 1e-6);
}

TEST(PointCloudIo, LoadsAsciiPly) {
    const auto path = testDir() / "sample.ply";
    std::ofstream out(path);
    out << "ply\nformat ascii 1.0\nelement vertex 2\n";
    out << "property float x\nproperty float y\nproperty float z\nend_header\n";
    out << "-1 0 1\n2 3 4\n";
    out.close();

    const auto cloud = loadPointCloud(path.string());
    ASSERT_EQ(cloud.size(), 2u);
    EXPECT_EQ(pointCloudFileFormat(path.string()), PointCloudFileFormat::Ply);
    EXPECT_NEAR(cloud[0].position.x(), -1.0, 1e-6);
    EXPECT_NEAR(cloud[1].position.z(), 4.0, 1e-6);
}