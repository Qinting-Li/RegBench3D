#include "metrics/degeneracy_metrics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace registration_lab {

double conditionNumber(const Eigen::MatrixXd& matrix) {
    if (matrix.rows() == 0 || matrix.cols() == 0) {
        return std::numeric_limits<double>::infinity();
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(matrix);
    const auto values = svd.singularValues();
    if (values.size() == 0 || values(values.size() - 1) < 1e-12) {
        return std::numeric_limits<double>::infinity();
    }
    return values(0) / values(values.size() - 1);
}

double hessianDegeneracyScore(const Eigen::MatrixXd& hessian) {
    const double cond = conditionNumber(hessian);
    if (!std::isfinite(cond)) {
        return 1.0;
    }
    return std::min(1.0, std::log10(std::max(1.0, cond)) / 12.0);
}

GeometryDegeneracyInfo analyzePointCloudDegeneracy(const PointCloud& cloud) {
    GeometryDegeneracyInfo info;
    if (cloud.size() < 50) {
        info.condition_number = std::numeric_limits<double>::infinity();
        info.degeneracy_score = 1.0;
        info.geometry_class = "sparse";
        return info;
    }

    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& point : cloud) mean += point.position;
    mean /= static_cast<double>(cloud.size());

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto& point : cloud) {
        const Eigen::Vector3d centered = point.position - mean;
        covariance += centered * centered.transpose();
    }
    covariance /= static_cast<double>(cloud.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    Eigen::Vector3d ascending = solver.eigenvalues().cwiseMax(0.0);
    info.eigenvalues = Eigen::Vector3d(ascending(2), ascending(1), ascending(0));

    const double l0 = std::max(info.eigenvalues(0), 1e-12);
    const double l1 = std::max(info.eigenvalues(1), 0.0);
    const double l2 = std::max(info.eigenvalues(2), 0.0);
    info.linear_ratio = l1 / l0;
    info.planar_ratio = l2 / l0;
    info.condition_number = l0 / std::max(l2, 1e-12);
    info.degeneracy_score = hessianDegeneracyScore(covariance);

    if (l0 < 1e-10) {
        info.geometry_class = "sparse";
    } else if (info.linear_ratio < 0.03) {
        info.geometry_class = "linear";
    } else if (info.planar_ratio < 0.03) {
        info.geometry_class = "planar";
    } else if (info.condition_number > 1e4 || !std::isfinite(info.condition_number)) {
        info.geometry_class = "ill_conditioned";
    } else {
        info.geometry_class = "full_3d";
    }
    return info;
}

}  // namespace registration_lab
