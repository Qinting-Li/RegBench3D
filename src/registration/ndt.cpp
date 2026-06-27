#include "registration/ndt.hpp"

#include "metrics/degeneracy_metrics.hpp"
#include "utils/timer.hpp"
#include "utils/transform_utils.hpp"

#include <cmath>
#include <limits>
#include <unordered_map>
#include <vector>

namespace registration_lab {
namespace {

struct VoxelKey {
    int x = 0;
    int y = 0;
    int z = 0;
    bool operator==(const VoxelKey& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct VoxelKeyHash {
    size_t operator()(const VoxelKey& key) const {
        size_t h = static_cast<size_t>(key.x) * 73856093u;
        h ^= static_cast<size_t>(key.y) * 19349663u;
        h ^= static_cast<size_t>(key.z) * 83492791u;
        return h;
    }
};

struct GaussianVoxel {
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    Eigen::Matrix3d information = Eigen::Matrix3d::Identity();
    int count = 0;
};

VoxelKey voxelOf(const Eigen::Vector3d& p, double size) {
    return {static_cast<int>(std::floor(p.x() / size)),
            static_cast<int>(std::floor(p.y() / size)),
            static_cast<int>(std::floor(p.z() / size))};
}

std::unordered_map<VoxelKey, GaussianVoxel, VoxelKeyHash> buildVoxelMap(const PointCloud& target, double voxel_size) {
    std::unordered_map<VoxelKey, std::vector<Eigen::Vector3d>, VoxelKeyHash> buckets;
    for (const auto& p : target) buckets[voxelOf(p.position, voxel_size)].push_back(p.position);

    std::unordered_map<VoxelKey, GaussianVoxel, VoxelKeyHash> voxels;
    for (const auto& item : buckets) {
        if (item.second.size() < 3) continue;
        GaussianVoxel voxel;
        voxel.count = static_cast<int>(item.second.size());
        for (const auto& p : item.second) voxel.mean += p;
        voxel.mean /= static_cast<double>(item.second.size());

        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const auto& p : item.second) {
            const Eigen::Vector3d d = p - voxel.mean;
            cov += d * d.transpose();
        }
        cov /= static_cast<double>(item.second.size());
        cov += 1e-3 * Eigen::Matrix3d::Identity();
        voxel.information = cov.inverse();
        voxels[item.first] = voxel;
    }
    return voxels;
}

bool findBestVoxel(const std::unordered_map<VoxelKey, GaussianVoxel, VoxelKeyHash>& voxels,
                   const Eigen::Vector3d& point,
                   double voxel_size,
                   const GaussianVoxel** best_voxel) {
    const VoxelKey center = voxelOf(point, voxel_size);
    double best_score = std::numeric_limits<double>::infinity();
    bool found = false;
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dz = -1; dz <= 1; ++dz) {
                const VoxelKey key{center.x + dx, center.y + dy, center.z + dz};
                const auto it = voxels.find(key);
                if (it == voxels.end()) continue;
                const Eigen::Vector3d r = point - it->second.mean;
                const double score = r.transpose() * it->second.information * r;
                if (score < best_score) {
                    best_score = score;
                    *best_voxel = &it->second;
                    found = true;
                }
            }
        }
    }
    return found;
}
}  // namespace

NDTRegistration::NDTRegistration(const RegistrationConfig& config) : RegistrationMethod(config) {}

std::string NDTRegistration::name() const {
    return "ndt";
}

RegistrationResult NDTRegistration::align(const PointCloud& source,
                                          const PointCloud& target,
                                          const Eigen::Matrix4d& initial_guess) {
    Timer timer;
    RegistrationResult result;
    result.transformation = initial_guess;
    if (source.size() < 6 || target.size() < 10) {
        result.failure_reason = "insufficient_points";
        result.runtime_ms = timer.elapsedMs();
        return result;
    }

    const auto voxels = buildVoxelMap(target, config_.voxel_size);
    if (voxels.empty()) {
        result.failure_reason = "empty_voxel_model";
        result.runtime_ms = timer.elapsedMs();
        return result;
    }

    double previous_rmse = std::numeric_limits<double>::infinity();
    Eigen::MatrixXd hessian = Eigen::MatrixXd::Identity(6, 6);
    for (int iter = 0; iter < config_.max_iterations; ++iter) {
        const PointCloud transformed = transformPointCloud(source, result.transformation);
        Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        double error = 0.0;
        int used = 0;

        for (const auto& point : transformed) {
            const GaussianVoxel* voxel = nullptr;
            if (!findBestVoxel(voxels, point.position, config_.voxel_size, &voxel)) continue;
            const Eigen::Vector3d r = point.position - voxel->mean;
            Eigen::Matrix<double, 3, 6> J;
            J << 0.0, point.position.z(), -point.position.y(), 1.0, 0.0, 0.0,
                -point.position.z(), 0.0, point.position.x(), 0.0, 1.0, 0.0,
                 point.position.y(), -point.position.x(), 0.0, 0.0, 0.0, 1.0;
            A += J.transpose() * voxel->information * J;
            b += J.transpose() * voxel->information * (-r);
            error += r.transpose() * voxel->information * r;
            ++used;
        }

        if (used < 6) {
            result.failure_reason = "not_enough_voxel_hits";
            break;
        }

        hessian = A;
        Eigen::Matrix<double, 6, 1> dx = A.ldlt().solve(b);
        if (!dx.allFinite()) {
            result.failure_reason = "linear_solve_failed";
            break;
        }
        const double step_limit = 0.5;
        if (dx.norm() > step_limit) dx *= step_limit / dx.norm();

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

