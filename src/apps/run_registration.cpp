#include "metrics/registration_metrics.hpp"
#include "registration/colored_icp.hpp"
#include "registration/gicp.hpp"
#include "registration/icp_point_to_plane.hpp"
#include "registration/icp_point_to_point.hpp"
#include "registration/ndt.hpp"
#include "utils/pointcloud_io.hpp"

#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

using namespace registration_lab;

namespace {

RegistrationConfig loadConfig(const std::string& path) {
    RegistrationConfig cfg;
    if (path.empty()) return cfg;
    YAML::Node y = YAML::LoadFile(path);
    if (y["max_iterations"]) cfg.max_iterations = y["max_iterations"].as<int>();
    if (y["max_correspondence_distance"]) cfg.max_correspondence_distance = y["max_correspondence_distance"].as<double>();
    if (y["transformation_epsilon"]) cfg.transformation_epsilon = y["transformation_epsilon"].as<double>();
    if (y["rmse_epsilon"]) cfg.rmse_epsilon = y["rmse_epsilon"].as<double>();
    if (y["robust_kernel_scale"]) cfg.robust_kernel_scale = y["robust_kernel_scale"].as<double>();
    if (y["voxel_size"]) cfg.voxel_size = y["voxel_size"].as<double>();
    if (y["normal_k"]) cfg.normal_k = y["normal_k"].as<int>();
    if (y["covariance_k"]) cfg.covariance_k = y["covariance_k"].as<int>();
    if (y["use_robust_kernel"]) cfg.use_robust_kernel = y["use_robust_kernel"].as<bool>();
    return cfg;
}

std::unique_ptr<RegistrationMethod> makeMethod(const std::string& name, const RegistrationConfig& cfg) {
    if (name == "point_to_point_icp") return std::make_unique<PointToPointICP>(cfg);
    if (name == "point_to_plane_icp") return std::make_unique<PointToPlaneICP>(cfg);
    if (name == "gicp" || name == "generalized_icp") return std::make_unique<GeneralizedICP>(cfg);
    if (name == "ndt") return std::make_unique<NDTRegistration>(cfg);
    if (name == "colored_icp") return std::make_unique<ColoredICP>(cfg);
    throw std::runtime_error("unknown method: " + name);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 5) {
        std::cerr << "usage: run_registration <method> <source> <target> <config.yaml> [gt.txt]\n";
        return 2;
    }
    try {
        const std::string method_name = argv[1];
        const PointCloud source = loadPointCloud(argv[2]);
        const PointCloud target = loadPointCloud(argv[3]);
        const RegistrationConfig cfg = loadConfig(argv[4]);
        auto method = makeMethod(method_name, cfg);
        const RegistrationResult result = method->align(source, target, Eigen::Matrix4d::Identity());

        std::cout << "method,rmse,fitness,iterations,runtime_ms,degeneracy_score,converged,failure_reason\n";
        std::cout << method->name() << ',' << result.rmse << ',' << result.fitness << ','
                  << result.iterations << ',' << result.runtime_ms << ',' << result.degeneracy_score
                  << ',' << result.converged << ',' << result.failure_reason << '\n';
        if (argc > 5) {
            const auto gt = loadTransform(argv[5]);
            const auto m = evaluateRegistration(result, gt);
            std::cout << "rotation_error_deg=" << m.rotation_error_deg
                      << " translation_error_m=" << m.translation_error_m << '\n';
        }
    } catch (const std::exception& e) {
        std::cerr << "registration failed: " << e.what() << '\n';
        return 1;
    }
    return 0;
}

