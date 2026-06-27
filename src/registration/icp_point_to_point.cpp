#include "registration/icp_point_to_point.hpp"

#include "metrics/degeneracy_metrics.hpp"
#include "utils/timer.hpp"
#include "utils/transform_utils.hpp"

#include <limits>
#include <stdexcept>

namespace registration_lab {
namespace {

struct Match {
    Eigen::Vector3d source;
    Eigen::Vector3d target;
    double squared_distance = 0.0;
};

bool nearestNeighbor(const Eigen::Vector3d& query,
                     const PointCloud& target,
                     double max_distance,
                     Eigen::Vector3d* nearest,
                     double* squared_distance) {
    double best = max_distance * max_distance;
    bool found = false;
    for (const auto& candidate : target) {
        const double d2 = (query - candidate.position).squaredNorm();
        if (d2 < best) {
            best = d2;
            *nearest = candidate.position;
            found = true;
        }
    }
    if (found) *squared_distance = best;
    return found;
}

std::vector<Match> collectMatches(const PointCloud& transformed_source,
                                  const PointCloud& target,
                                  double max_distance) {
    std::vector<Match> matches;
    matches.reserve(transformed_source.size());
    for (const auto& point : transformed_source) {
        Eigen::Vector3d nearest;
        double d2 = 0.0;
        if (nearestNeighbor(point.position, target, max_distance, &nearest, &d2)) {
            matches.push_back({point.position, nearest, d2});
        }
    }
    return matches;
}

double computeRmse(const std::vector<Match>& matches) {
    if (matches.empty()) return std::numeric_limits<double>::infinity();
    double sum = 0.0;
    for (const auto& m : matches) sum += m.squared_distance;
    return std::sqrt(sum / static_cast<double>(matches.size()));
}

}  // namespace

PointToPointICP::PointToPointICP(const RegistrationConfig& config) : RegistrationMethod(config) {}

std::string PointToPointICP::name() const {
    return "point_to_point_icp";
}

Eigen::Matrix4d estimateRigidTransformSVD(const std::vector<Eigen::Vector3d>& source,
                                          const std::vector<Eigen::Vector3d>& target) {
    if (source.size() != target.size() || source.size() < 3) {
        throw std::runtime_error("SVD transform estimation requires at least three paired points");
    }

    Eigen::Vector3d source_mean = Eigen::Vector3d::Zero();
    Eigen::Vector3d target_mean = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < source.size(); ++i) {
        source_mean += source[i];
        target_mean += target[i];
    }
    source_mean /= static_cast<double>(source.size());
    target_mean /= static_cast<double>(target.size());

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (size_t i = 0; i < source.size(); ++i) {
        covariance += (source[i] - source_mean) * (target[i] - target_mean).transpose();
    }

    Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d rotation = svd.matrixV() * svd.matrixU().transpose();
    if (rotation.determinant() < 0.0) {
        Eigen::Matrix3d V = svd.matrixV();
        V.col(2) *= -1.0;
        rotation = V * svd.matrixU().transpose();
    }

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = rotation;
    transform.block<3, 1>(0, 3) = target_mean - rotation * source_mean;
    return transform;
}

RegistrationResult PointToPointICP::align(const PointCloud& source,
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

    double previous_rmse = std::numeric_limits<double>::infinity();
    Eigen::MatrixXd last_hessian = Eigen::MatrixXd::Identity(6, 6);

    for (int iter = 0; iter < config_.max_iterations; ++iter) {
        const PointCloud transformed = transformPointCloud(source, result.transformation);
        const auto matches = collectMatches(transformed, target, config_.max_correspondence_distance);
        if (matches.size() < 3) {
            result.failure_reason = "not_enough_correspondences";
            break;
        }

        std::vector<Eigen::Vector3d> src;
        std::vector<Eigen::Vector3d> dst;
        src.reserve(matches.size());
        dst.reserve(matches.size());
        for (const auto& match : matches) {
            src.push_back(match.source);
            dst.push_back(match.target);
        }

        const Eigen::Matrix4d update = estimateRigidTransformSVD(src, dst);
        result.transformation = update * result.transformation;
        result.rmse = computeRmse(matches);
        result.fitness = static_cast<double>(matches.size()) / static_cast<double>(source.size());
        result.iterations = iter + 1;

        last_hessian = Eigen::MatrixXd::Zero(6, 6);
        for (const auto& match : matches) {
            Eigen::Matrix<double, 3, 6> J;
            const Eigen::Vector3d p = match.source;
            J << 0.0, p.z(), -p.y(), 1.0, 0.0, 0.0,
                -p.z(), 0.0, p.x(), 0.0, 1.0, 0.0,
                 p.y(), -p.x(), 0.0, 0.0, 0.0, 1.0;
            last_hessian += J.transpose() * J;
        }

        if (std::abs(previous_rmse - result.rmse) < config_.rmse_epsilon ||
            transformDeltaNorm(update) < config_.transformation_epsilon) {
            result.converged = true;
            break;
        }
        previous_rmse = result.rmse;
    }

    if (!result.converged && result.failure_reason.empty()) {
        result.failure_reason = "max_iterations";
    }
    result.degeneracy_score = hessianDegeneracyScore(last_hessian);
    result.runtime_ms = timer.elapsedMs();
    return result;
}

}  // namespace registration_lab

