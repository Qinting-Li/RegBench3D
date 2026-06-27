#include "metrics/registration_metrics.hpp"
#include "registration/colored_icp.hpp"
#include "registration/gicp.hpp"
#include "registration/icp_point_to_plane.hpp"
#include "registration/icp_point_to_point.hpp"
#include "registration/ndt.hpp"
#include "utils/pointcloud_io.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

using namespace registration_lab;

namespace {

std::unique_ptr<RegistrationMethod> methodFor(const std::string& name, const RegistrationConfig& cfg) {
    if (name == "point_to_point_icp") return std::make_unique<PointToPointICP>(cfg);
    if (name == "point_to_plane_icp") return std::make_unique<PointToPlaneICP>(cfg);
    if (name == "gicp" || name == "generalized_icp") return std::make_unique<GeneralizedICP>(cfg);
    if (name == "ndt") return std::make_unique<NDTRegistration>(cfg);
    if (name == "colored_icp") return std::make_unique<ColoredICP>(cfg);
    throw std::runtime_error("unknown method: " + name);
}

RegistrationConfig configFromYaml(const YAML::Node& y) {
    RegistrationConfig c;
    if (y["max_iterations"]) c.max_iterations = y["max_iterations"].as<int>();
    if (y["max_correspondence_distance"]) c.max_correspondence_distance = y["max_correspondence_distance"].as<double>();
    if (y["voxel_size"]) c.voxel_size = y["voxel_size"].as<double>();
    if (y["normal_k"]) c.normal_k = y["normal_k"].as<int>();
    if (y["covariance_k"]) c.covariance_k = y["covariance_k"].as<int>();
    if (y["robust_kernel_scale"]) c.robust_kernel_scale = y["robust_kernel_scale"].as<double>();
    return c;
}

}  // namespace

int main(int argc, char** argv) {
    std::string config_path = "configs/benchmark.yaml";
    std::string data_root_override;
    std::string out_csv_override;
    std::string out_json_override;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        } else if (arg == "--data" && i + 1 < argc) {
            data_root_override = argv[++i];
        } else if (arg == "--output" && i + 1 < argc) {
            out_csv_override = argv[++i];
        } else if (arg == "--json" && i + 1 < argc) {
            out_json_override = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "usage: run_benchmark [--config benchmark.yaml] [--data data/synthetic] [--output results/benchmark.csv] [--json results/benchmark.json]\n";
            return 0;
        } else if (arg.rfind("--", 0) == 0) {
            throw std::runtime_error("unknown argument: " + arg);
        } else {
            config_path = arg;
        }
    }

    try {
        YAML::Node cfg_yaml = YAML::LoadFile(config_path);
        const std::string data_root = data_root_override.empty()
            ? cfg_yaml["data_root"].as<std::string>("data/synthetic")
            : data_root_override;
        const std::string out_csv = out_csv_override.empty()
            ? cfg_yaml["output_csv"].as<std::string>("results/benchmark.csv")
            : out_csv_override;
        std::string out_json = out_json_override.empty()
            ? cfg_yaml["output_json"].as<std::string>("results/benchmark.json")
            : out_json_override;
        if (!out_csv_override.empty() && out_json_override.empty()) {
            out_json = (std::filesystem::path(out_csv).parent_path() / "benchmark.json").string();
        }
        std::filesystem::create_directories(std::filesystem::path(out_csv).parent_path());
        std::filesystem::create_directories(std::filesystem::path(out_json).parent_path());

        const auto methods = cfg_yaml["methods"].as<std::vector<std::string>>();
        const auto scenarios = cfg_yaml["scenarios"].as<std::vector<std::string>>();
        const RegistrationConfig base_cfg = configFromYaml(cfg_yaml["registration"]);

        std::ofstream csv(out_csv);
        std::ofstream json(out_json);
        csv << "scenario,method,rotation_error_deg,translation_error_m,rmse,fitness,iterations,"
               "runtime_ms,converged,degeneracy_score,failure_reason\n";
        json << "[\n";
        bool first_json = true;

        for (const auto& scenario : scenarios) {
            const auto dir = std::filesystem::path(data_root) / scenario;
            const PointCloud source = loadPointCloud((dir / "source.pcd").string());
            const PointCloud target = loadPointCloud((dir / "target.pcd").string());
            const Eigen::Matrix4d gt = loadTransform((dir / "ground_truth.txt").string());

            for (const auto& method_name : methods) {
                auto method = methodFor(method_name, base_cfg);
                const RegistrationResult result = method->align(source, target, Eigen::Matrix4d::Identity());
                const auto m = evaluateRegistration(result, gt);
                csv << scenario << ',' << method->name() << ',' << m.rotation_error_deg << ','
                    << m.translation_error_m << ',' << m.rmse << ',' << m.fitness << ','
                    << m.iterations << ',' << m.runtime_ms << ',' << m.converged << ','
                    << m.degeneracy_score << ',' << m.failure_reason << '\n';

                if (!first_json) json << ",\n";
                first_json = false;
                json << "  {\"scenario\":\"" << scenario << "\",\"method\":\"" << method->name()
                     << "\",\"rotation_error_deg\":" << m.rotation_error_deg
                     << ",\"translation_error_m\":" << m.translation_error_m
                     << ",\"rmse\":" << m.rmse << ",\"fitness\":" << m.fitness
                     << ",\"iterations\":" << m.iterations << ",\"runtime_ms\":" << m.runtime_ms
                     << ",\"converged\":" << (m.converged ? "true" : "false")
                     << ",\"degeneracy_score\":" << m.degeneracy_score
                     << ",\"failure_reason\":\"" << m.failure_reason << "\"}";
            }
        }
        json << "\n]\n";
        std::cout << "wrote " << out_csv << " and " << out_json << '\n';
    } catch (const std::exception& e) {
        std::cerr << "benchmark failed: " << e.what() << '\n';
        return 1;
    }
    return 0;
}

