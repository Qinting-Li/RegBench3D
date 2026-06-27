#pragma once

#include "registration/base_registration.hpp"

#include <string>

namespace registration_lab {

enum class PointCloudFileFormat {
    KittiBin,
    Pcd,
    Ply,
    XyzText,
    Unknown
};

PointCloudFileFormat pointCloudFileFormat(const std::string& path);
PointCloud loadPointCloud(const std::string& path);
void savePointCloud(const std::string& path, const PointCloud& cloud);
void saveTransform(const std::string& path, const Eigen::Matrix4d& transform);
Eigen::Matrix4d loadTransform(const std::string& path);

}  // namespace registration_lab