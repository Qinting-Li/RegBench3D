#include "utils/pointcloud_io.hpp"
#include "utils/transform_utils.hpp"

#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <random>
#include <string>
#include <vector>

using namespace registration_lab;

namespace {

PointCloud makeBaseCloud(int n, const std::string& scenario) {
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(-5.0, 5.0);
    std::uniform_real_distribution<double> corridor_x(-25.0, 25.0);
    PointCloud cloud;
    cloud.reserve(n);
    for (int i = 0; i < n; ++i) {
        PointXYZRGBN p;
        if (scenario == "planar_degeneracy") {
            p.position = Eigen::Vector3d(u(rng), u(rng), 0.02 * u(rng));
        } else if (scenario == "corridor_degeneracy") {
            p.position = Eigen::Vector3d(corridor_x(rng), (i % 2 ? -1.2 : 1.2) + 0.02 * u(rng), 0.08 * u(rng));
        } else if (scenario == "symmetric_structure") {
            const double a = (i % 4) * 3.14159265358979323846 / 2.0;
            p.position = Eigen::Vector3d(3.0 * std::cos(a) + 0.2 * u(rng), 3.0 * std::sin(a) + 0.2 * u(rng), u(rng));
        } else {
            p.position = Eigen::Vector3d(u(rng), u(rng), u(rng));
        }
        p.color = Eigen::Vector3d((p.position.x() + 5.0) / 10.0,
                                  (p.position.y() + 5.0) / 10.0,
                                  (p.position.z() + 5.0) / 10.0);
        p.has_color = scenario == "rgb_assisted";
        cloud.push_back(p);
    }
    return cloud;
}

PointCloud degrade(PointCloud cloud, const std::string& scenario) {
    std::mt19937 rng(13);
    std::normal_distribution<double> noise(0.0, scenario == "gaussian_noise" ? 0.08 : 0.01);
    for (auto& p : cloud) p.position += Eigen::Vector3d(noise(rng), noise(rng), noise(rng));

    if (scenario == "outliers") {
        std::uniform_real_distribution<double> u(-15.0, 15.0);
        for (int i = 0; i < 100; ++i) {
            PointXYZRGBN p;
            p.position = Eigen::Vector3d(u(rng), u(rng), u(rng));
            cloud.push_back(p);
        }
    }
    if (scenario == "partial_overlap" || scenario == "low_overlap") {
        const double keep = scenario == "low_overlap" ? 0.28 : 0.55;
        PointCloud filtered;
        for (size_t i = 0; i < cloud.size(); ++i) {
            if (static_cast<double>(i) / static_cast<double>(cloud.size()) < keep) filtered.push_back(cloud[i]);
        }
        cloud = filtered;
    }
    if (scenario == "sparse_point_cloud" && cloud.size() > 40) cloud.resize(40);
    return cloud;
}

}  // namespace

int main(int argc, char** argv) {
    std::string out_dir = "data/synthetic";
    std::string config_path;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--output" && i + 1 < argc) {
            out_dir = argv[++i];
        } else if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "usage: generate_synthetic_cases [--config benchmark.yaml] [--output data/synthetic]\n";
            return 0;
        } else if (arg.rfind("--", 0) == 0) {
            throw std::runtime_error("unknown argument: " + arg);
        } else {
            out_dir = arg;
        }
    }
    (void)config_path;
    std::filesystem::create_directories(out_dir);
    const std::vector<std::string> scenarios = {
        "clean", "gaussian_noise", "outliers", "partial_overlap", "low_overlap",
        "planar_degeneracy", "corridor_degeneracy", "symmetric_structure",
        "large_initial_pose_error", "sparse_point_cloud", "rgb_assisted"
    };

    const Eigen::Matrix4d default_gt = makeTransform(0.8, -0.4, 0.25, 0.08, -0.04, 0.18);
    const Eigen::Matrix4d large_error_gt = makeTransform(2.5, -1.5, 0.8, 0.25, -0.18, 0.65);
    for (const auto& scenario : scenarios) {
        const auto dir = std::filesystem::path(out_dir) / scenario;
        std::filesystem::create_directories(dir);
        const Eigen::Matrix4d gt = scenario == "large_initial_pose_error" ? large_error_gt : default_gt;
        PointCloud target = makeBaseCloud(900, scenario);
        if (scenario == "sparse_point_cloud" && target.size() > 40) target.resize(40);
        PointCloud source = transformPointCloud(target, gt.inverse());
        source = degrade(source, scenario);
        savePointCloud((dir / "source.pcd").string(), source);
        savePointCloud((dir / "target.pcd").string(), target);
        saveTransform((dir / "ground_truth.txt").string(), gt);
    }
    std::cout << "wrote synthetic cases to " << out_dir << '\n';
    return 0;
}

