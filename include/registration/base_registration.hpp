#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace registration_lab {

struct PointXYZRGBN {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();
    Eigen::Vector3d color = Eigen::Vector3d::Zero();
    double intensity = 0.0;
    bool has_color = false;
    bool has_normal = false;
    bool has_intensity = false;
};

using PointCloud = std::vector<PointXYZRGBN>;

struct RegistrationConfig {
    int max_iterations = 50;
    double max_correspondence_distance = 1.0;
    double transformation_epsilon = 1e-6;
    double rmse_epsilon = 1e-6;
    double robust_kernel_scale = 0.2;
    double voxel_size = 1.0;
    int normal_k = 20;
    int covariance_k = 20;
    bool use_robust_kernel = true;
};

struct RegistrationResult {
    Eigen::Matrix4d transformation = Eigen::Matrix4d::Identity();
    double rmse = 0.0;
    double fitness = 0.0;
    int iterations = 0;
    double runtime_ms = 0.0;
    double degeneracy_score = 0.0;
    bool converged = false;
    std::string failure_reason;
};

class RegistrationMethod {
public:
    explicit RegistrationMethod(RegistrationConfig config) : config_(config) {}
    virtual ~RegistrationMethod() = default;

    virtual std::string name() const = 0;
    virtual RegistrationResult align(const PointCloud& source,
                                     const PointCloud& target,
                                     const Eigen::Matrix4d& initial_guess) = 0;

protected:
    RegistrationConfig config_;
};

}  // namespace registration_lab