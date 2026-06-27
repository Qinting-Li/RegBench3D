#include "registration/colored_icp.hpp"

#include "metrics/degeneracy_metrics.hpp"
#include "registration/icp_point_to_plane.hpp"
#include "utils/timer.hpp"
#include "utils/transform_utils.hpp"

#include <limits>

namespace registration_lab {
namespace {

bool allColored(const PointCloud& cloud) {
    for (const auto& p : cloud) {
        if (!p.has_color) return false;
    }
    return !cloud.empty();
}

bool nearestColored(const Eigen::Vector3d& q,
                    const PointCloud& target,
                    double max_distance,
                    PointXYZRGBN* nearest) {
    double best = max_distance * max_distance;
    bool found = false;
    for (const auto& point : target) {
        if (!point.has_color || !point.has_normal) continue;
        const double d2 = (point.position - q).squaredNorm();
        if (d2 < best) {
            best = d2;
            *nearest = point;
            found = true;
        }
    }
    return found;
}

}  // namespace

ColoredICP::ColoredICP(const RegistrationConfig& config) : RegistrationMethod(config) {}

std::string ColoredICP::name() const {
    return "colored_icp";
}

RegistrationResult ColoredICP::align(const PointCloud& source,
                                     const PointCloud& target,
                                     const Eigen::Matrix4d& initial_guess) {
    Timer timer;
    RegistrationResult result;
    result.transformation = initial_guess;
    if (!allColored(source) || !allColored(target)) {
        result.failure_reason = "rgb_required";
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
        double error = 0.0;
        int used = 0;

        for (const auto& point : transformed) {
            PointXYZRGBN nearest;
            if (!nearestColored(point.position, target_with_normals, config_.max_correspondence_distance, &nearest)) {
                continue;
            }
            const double geo_residual = nearest.normal.dot(point.position - nearest.position);
            const double color_residual = (point.color - nearest.color).mean();

            Eigen::Matrix<double, 1, 6> Jg;
            Jg.head<3>() = point.position.cross(nearest.normal);
            Jg.tail<3>() = nearest.normal;

            Eigen::Matrix<double, 1, 6> Jc = Eigen::Matrix<double, 1, 6>::Zero();
            Jc.tail<3>() = Eigen::Vector3d::Constant(0.05);

            A += Jg.transpose() * Jg + 0.2 * Jc.transpose() * Jc;
            b += Jg.transpose() * (-geo_residual) + 0.2 * Jc.transpose() * (-color_residual);
            error += geo_residual * geo_residual + 0.2 * color_residual * color_residual;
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
        result.transformation = expSE3(dx) * result.transformation;
        result.rmse = std::sqrt(error / static_cast<double>(used));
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

