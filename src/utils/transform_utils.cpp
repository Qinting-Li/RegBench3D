#include "utils/transform_utils.hpp"

#include <cmath>

namespace registration_lab {

PointCloud transformPointCloud(const PointCloud& cloud, const Eigen::Matrix4d& transform) {
    PointCloud out = cloud;
    const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
    const Eigen::Vector3d translation = transform.block<3, 1>(0, 3);
    for (auto& point : out) {
        point.position = rotation * point.position + translation;
        if (point.has_normal) {
            point.normal = rotation * point.normal;
        }
    }
    return out;
}

Eigen::Matrix4d expSE3(const Eigen::Matrix<double, 6, 1>& xi) {
    const Eigen::Vector3d omega = xi.head<3>();
    const Eigen::Vector3d upsilon = xi.tail<3>();
    const double theta = omega.norm();

    Eigen::Matrix3d omega_hat = Eigen::Matrix3d::Zero();
    omega_hat << 0.0, -omega.z(), omega.y(),
                 omega.z(), 0.0, -omega.x(),
                 -omega.y(), omega.x(), 0.0;

    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d V = Eigen::Matrix3d::Identity();
    if (theta < 1e-12) {
        rotation += omega_hat;
        V += 0.5 * omega_hat;
    } else {
        const double theta2 = theta * theta;
        rotation += std::sin(theta) / theta * omega_hat
                  + (1.0 - std::cos(theta)) / theta2 * omega_hat * omega_hat;
        V += (1.0 - std::cos(theta)) / theta2 * omega_hat
           + (theta - std::sin(theta)) / (theta2 * theta) * omega_hat * omega_hat;
    }

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = rotation;
    transform.block<3, 1>(0, 3) = V * upsilon;
    return transform;
}

Eigen::Matrix4d makeTransform(double tx, double ty, double tz, double roll, double pitch, double yaw) {
    const Eigen::AngleAxisd rx(roll, Eigen::Vector3d::UnitX());
    const Eigen::AngleAxisd ry(pitch, Eigen::Vector3d::UnitY());
    const Eigen::AngleAxisd rz(yaw, Eigen::Vector3d::UnitZ());
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = (rz * ry * rx).toRotationMatrix();
    transform.block<3, 1>(0, 3) = Eigen::Vector3d(tx, ty, tz);
    return transform;
}

double transformDeltaNorm(const Eigen::Matrix4d& update) {
    const double translation = update.block<3, 1>(0, 3).norm();
    const double rotation = (update.block<3, 3>(0, 0) - Eigen::Matrix3d::Identity()).norm();
    return translation + rotation;
}

}  // namespace registration_lab

