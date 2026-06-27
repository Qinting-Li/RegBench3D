#include "registration/gicp.hpp"

#include "metrics/degeneracy_metrics.hpp"
#include "registration/icp_point_to_plane.hpp"
#include "utils/timer.hpp"
#include "utils/transform_utils.hpp"

#include <algorithm>
#include <limits>
#include <utility>
#include <vector>

namespace registration_lab {
namespace {

struct CovPoint {
    PointXYZRGBN point;
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();
};

std::vector<size_t> nearestIndices(const PointCloud& cloud, const Eigen::Vector3d& q, int k) {
    std::vector<std::pair<double, size_t>> distances;
    distances.reserve(cloud.size());
    for (size_t i = 0; i < cloud.size(); ++i) distances.emplace_back((cloud[i].position - q).squaredNorm(), i);
    const size_t count = std::min<size_t>(std::max(3, k), distances.size());
    std::nth_element(distances.begin(), distances.begin() + static_cast<std::ptrdiff_t>(count - 1), distances.end());
    std::vector<size_t> out;
    out.reserve(count);
    for (size_t i = 0; i < count; ++i) out.push_back(distances[i].second);
    return out;
}

std::vector<CovPoint> estimateCovariances(const PointCloud& cloud, int k) {
    std::vector<CovPoint> out;
    out.reserve(cloud.size());
    for (const auto& p : cloud) {
        const auto idx = nearestIndices(cloud, p.position, k);
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto i : idx) mean += cloud[i].position;
        mean /= static_cast<double>(idx.size());

        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const auto i : idx) {
            const Eigen::Vector3d d = cloud[i].position - mean;
            cov += d * d.transpose();
        }
        cov /= static_cast<double>(idx.size());

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
        Eigen::Vector3d values = solver.eigenvalues().cwiseMax(1e-5);
        values(0) = std::max(values(0), 1e-3 * values(2));

        CovPoint cp;
        cp.point = p;
        cp.covariance = solver.eigenvectors() * values.asDiagonal() * solver.eigenvectors().transpose();
        out.push_back(cp);
    }
    return out;
}

bool nearestCovPoint(const Eigen::Vector3d& q,
                     const std::vector<CovPoint>& target,
                     double max_distance,
                     CovPoint* nearest,
                     double* d2) {
    double best = max_distance * max_distance;
    bool found = false;
    for (const auto& p : target) {
        const double dist = (p.point.position - q).squaredNorm();
        if (dist < best) {
            best = dist;
            *nearest = p;
            found = true;
        }
    }
    if (found) *d2 = best;
    return found;
}

}  // namespace

GeneralizedICP::GeneralizedICP(const RegistrationConfig& config) : RegistrationMethod(config) {}

std::string GeneralizedICP::name() const {
    return "generalized_icp";
}

RegistrationResult GeneralizedICP::align(const PointCloud& source,
                                         const PointCloud& target,
                                         const Eigen::Matrix4d& initial_guess) {
    Timer timer;
    RegistrationResult result;
    result.transformation = initial_guess;
    if (source.size() < 6 || target.size() < 6) {
        result.failure_reason = "insufficient_points";
        result.runtime_ms = timer.elapsedMs();
        return result;
    }

    const auto target_cov = estimateCovariances(target, config_.covariance_k);
    double previous_rmse = std::numeric_limits<double>::infinity();
    Eigen::MatrixXd hessian = Eigen::MatrixXd::Identity(6, 6);

    for (int iter = 0; iter < config_.max_iterations; ++iter) {
        const PointCloud transformed = transformPointCloud(source, result.transformation);
        Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        double error = 0.0;
        int used = 0;

        for (const auto& point : transformed) {
            CovPoint nearest;
            double d2 = 0.0;
            if (!nearestCovPoint(point.position, target_cov, config_.max_correspondence_distance, &nearest, &d2)) {
                continue;
            }

            const Eigen::Vector3d r = point.position - nearest.point.position;
            Eigen::Matrix3d information = nearest.covariance + 1e-3 * Eigen::Matrix3d::Identity();
            information = information.inverse();

            Eigen::Matrix<double, 3, 6> J;
            J << 0.0, point.position.z(), -point.position.y(), 1.0, 0.0, 0.0,
                -point.position.z(), 0.0, point.position.x(), 0.0, 1.0, 0.0,
                 point.position.y(), -point.position.x(), 0.0, 0.0, 0.0, 1.0;
            A += J.transpose() * information * J;
            b += J.transpose() * information * (-r);
            error += r.transpose() * information * r;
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

