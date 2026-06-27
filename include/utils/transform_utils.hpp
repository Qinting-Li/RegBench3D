#pragma once

#include "registration/base_registration.hpp"

namespace registration_lab {

PointCloud transformPointCloud(const PointCloud& cloud, const Eigen::Matrix4d& transform);
Eigen::Matrix4d expSE3(const Eigen::Matrix<double, 6, 1>& xi);
Eigen::Matrix4d makeTransform(double tx, double ty, double tz, double roll, double pitch, double yaw);
double transformDeltaNorm(const Eigen::Matrix4d& update);

}  // namespace registration_lab

