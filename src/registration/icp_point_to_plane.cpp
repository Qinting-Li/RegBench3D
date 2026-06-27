#include "registration/icp_point_to_plane.hpp"

#include "metrics/degeneracy_metrics.hpp"
#include "utils/timer.hpp"
#include "utils/transform_utils.hpp"

#include <algorithm>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

namespace registration_lab {
namespace {

double robustWeight(double residual, double scale) {
    const double a = std::abs(residual);
    if (scale <= 0.0 || a <= scale) return 1.0;
    return scale / a;
}

std::vector<size_t> kNearestIndices(const PointCloud& cloud, const Eigen::Vector3d& q, int k) {
    std::vector<std::pair<double, size_t>> distances;
    distances.reserve(cloud.size());
    for (size_t i = 0; i < cloud.size(); ++i) {
        distances.emplace_back((cloud[i].position - q).squaredNorm(), i);
    }
    const size_t count = std::min<size_t>(std::max(1, k), distances.size());
    std::nth_element(distances.begin(), distances.begin() + static_cast<std::ptrdiff_t>(count - 1), distances.end());
    std::vector<size_t> indices;
    indices.reserve(count);
    for (size_t i = 0; i < count; ++i) indices.push_back(distances[i].second);
    return indices;
}

bool nearestPointWithNormal(const Eigen::Vector3d& query,
                            const PointCloud& target,
                            double max_distance,
                            PointXYZRGBN* nearest,
                            double* d2) {
    double best = max_distance * max_distance;
    bool found = false;
    for (const auto& point : target) {
        if (!point.has_normal) continue;
        const double dist = (query - point.position).squaredNorm();
        if (dist < best) {
            best = dist;
            *nearest = point;
            found = true;
        }
    }
    if (found) *d2 = best;
    return found;
}

}  // namespace

PointToPlaneICP::PointToPlaneICP(const RegistrationConfig& config) : RegistrationMethod(config) {}

std::string PointToPlaneICP::name() const {
    return "point_to_plane_icp";
}

void estimateNormals(PointCloud& cloud, int k) {
    if (cloud.size() < 3) return;
    for (auto& point : cloud) {
        const auto indices = kNearestIndices(cloud, point.position, k);
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto idx : indices) mean += cloud[idx].position;
        mean /= static_cast<double>(indices.size());

        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        for (const auto idx : indices) {
            const Eigen::Vector3d centered = cloud[idx].position - mean;
            covariance += centered * centered.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
        point.normal = solver.eigenvectors().col(0).normalized();
        point.has_normal = true;
    }
}

RegistrationResult PointToPlaneICP::align(const PointCloud& source,
                                          const PointCloud& target,
                                          const Eigen::Matrix4d& initial_guess) {
    Timer timer;
    RegistrationResult result;
    result.transformation = initial_guess;
    if (source.size() < 3 || target.size() < 3) {
        result.failure_reason = "insufficient_points";
        result.runtime_ms = timer.elapsedMs();
        return result;
    }

    PointCloud target_with_normals = target;
    estimateNormals(target_with_normals, config_.normal_k);
    double previous_rmse = std::numeric_limits<double>::infinity();
    Eigen::MatrixXd hessian = Eigen::MatrixXd::Identity(6, 6);

    for (int iter = 0; iter < config_.max_iterations; ++iter) {
        const PointCloud transformed = transformPointCloud(source, result.transformation);
        Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        double squared_error = 0.0;
        int used = 0;

        for (const auto& point : transformed) {
            PointXYZRGBN nearest;
            double d2 = 0.0;
            if (!nearestPointWithNormal(point.position, target_with_normals,
                                        config_.max_correspondence_distance, &nearest, &d2)) {
                continue;
            }
            const Eigen::Vector3d residual_vec = point.position - nearest.position;
            const double residual = nearest.normal.dot(residual_vec);
            const double weight = config_.use_robust_kernel ? robustWeight(residual, config_.robust_kernel_scale) : 1.0;

            Eigen::Matrix<double, 1, 6> J;
            J.head<3>() = point.position.cross(nearest.normal);
            J.tail<3>() = nearest.normal;
            A += weight * J.transpose() * J;
            b += weight * J.transpose() * (-residual);
            squared_error += residual * residual;
            ++used;
        }

        if (used < 6) {
            result.failure_reason = "not_enough_correspondences";
            break;
        }

        hessian = A;
        const Eigen::Matrix<double, 6, 1> dx = A.ldlt().solve(b);
        if (!dx.allFinite()) {
            result.failure_reason = "linear_solve_failed";
            break;
        }
        const Eigen::Matrix4d update = expSE3(dx);
        result.transformation = update * result.transformation;
        result.rmse = std::sqrt(squared_error / static_cast<double>(used));
        result.fitness = static_cast<double>(used) / static_cast<double>(source.size());
        result.iterations = iter + 1;

        if (std::abs(previous_rmse - result.rmse) < config_.rmse_epsilon ||
            dx.norm() < config_.transformation_epsilon) {
            result.converged = true;
            break;
        }
        previous_rmse = result.rmse;
    }

    if (!result.converged && result.failure_reason.empty()) result.failure_reason = "max_iterations";
    result.degeneracy_score = hessianDegeneracyScore(hessian);
    result.runtime_ms = timer.elapsedMs();
    return result;
}

}  // namespace registration_lab

