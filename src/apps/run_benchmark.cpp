#include "metrics/degeneracy_metrics.hpp"
#include "metrics/registration_metrics.hpp"
#include "registration/colored_icp.hpp"
#include "registration/gicp.hpp"
#include "registration/icp_point_to_plane.hpp"
#include "registration/icp_point_to_point.hpp"
#include "registration/ndt.hpp"
#include "utils/pointcloud_io.hpp"
#include "utils/transform_utils.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

#if defined(REGISTRATION_LAB_ENABLE_PCL_BASELINE) && defined(REGISTRATION_LAB_WITH_PCL)
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#endif

using namespace registration_lab;

namespace {

constexpr double kPi = 3.14159265358979323846;
const double kNan = std::numeric_limits<double>::quiet_NaN();

struct CliOptions {
    std::string config_path = "configs/benchmark.yaml";
    std::string data_root_override;
    std::string out_csv_override;
    std::string out_json_override;
};

struct RunContext {
    std::ofstream csv;
    std::ofstream json;
    bool json_enabled = false;
    bool first_json = true;
};

struct Row {
    std::string scenario;
    std::string pair_name;
    std::string method;
    std::string sweep_type;
    bool success = false;
    std::string failure_reason;
    double initial_rotation_error_deg = kNan;
    double initial_translation_error_m = kNan;
    double final_rotation_error_deg = kNan;
    double final_translation_error_m = kNan;
    double improvement_ratio = kNan;
    double rmse = 0.0;
    double fitness = 0.0;
    double inlier_ratio = 0.0;
    int iterations = 0;
    double runtime_ms = 0.0;
    double degeneracy_score = 0.0;
    double condition_number = 0.0;
    std::string geometry_class;
    double lambda0 = 0.0;
    double lambda1 = 0.0;
    double lambda2 = 0.0;
    double linear_ratio = 0.0;
    double planar_ratio = 0.0;
    double rotation_perturbation_deg = kNan;
    double translation_perturbation_m = kNan;
    double overlap_ratio = kNan;
    double noise_sigma = kNan;
    double outlier_ratio = kNan;
    bool structured_outlier = false;
};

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
    if (!y) return c;
    if (y["max_iterations"]) c.max_iterations = y["max_iterations"].as<int>();
    if (y["max_correspondence_distance"]) c.max_correspondence_distance = y["max_correspondence_distance"].as<double>();
    if (y["transformation_epsilon"]) c.transformation_epsilon = y["transformation_epsilon"].as<double>();
    if (y["rmse_epsilon"]) c.rmse_epsilon = y["rmse_epsilon"].as<double>();
    if (y["voxel_size"]) c.voxel_size = y["voxel_size"].as<double>();
    if (y["normal_k"]) c.normal_k = y["normal_k"].as<int>();
    if (y["covariance_k"]) c.covariance_k = y["covariance_k"].as<int>();
    if (y["robust_kernel_scale"]) c.robust_kernel_scale = y["robust_kernel_scale"].as<double>();
    if (y["use_robust_kernel"]) c.use_robust_kernel = y["use_robust_kernel"].as<bool>();
    return c;
}

std::vector<std::string> methodsFromYaml(const YAML::Node& cfg) {
    if (cfg["methods"]) return cfg["methods"].as<std::vector<std::string>>();
    return {"point_to_point_icp", "point_to_plane_icp", "gicp", "ndt"};
}

std::string jsonEscape(std::string value) {
    std::string out;
    for (char ch : value) {
        if (ch == '"') out += "\\\"";
        else if (ch == '\\') out += "\\\\";
        else out += ch;
    }
    return out;
}

std::filesystem::path resolvePath(const std::filesystem::path& base, const std::string& path) {
    std::filesystem::path p(path);
    if (p.is_absolute()) return p;
    return base / p;
}

double improvementRatio(double initial_rotation, double initial_translation,
                        double final_rotation, double final_translation) {
    if (!std::isfinite(initial_rotation) || !std::isfinite(final_rotation)) return kNan;
    const double initial = initial_rotation + initial_translation;
    const double final = final_rotation + final_translation;
    if (initial < 1e-12) return final < 1e-12 ? 1.0 : 0.0;
    return std::max(0.0, (initial - final) / initial);
}

PointCloud makeBaseCloud(int n, const std::string& scenario = "clean") {
    std::mt19937 rng(17);
    std::uniform_real_distribution<double> u(-5.0, 5.0);
    PointCloud cloud;
    cloud.reserve(n);
    for (int i = 0; i < n; ++i) {
        PointXYZRGBN p;
        if (scenario == "planar_degeneracy") {
            p.position = Eigen::Vector3d(u(rng), u(rng), 0.02 * u(rng));
        } else if (scenario == "corridor_degeneracy") {
            std::uniform_real_distribution<double> x(-25.0, 25.0);
            p.position = Eigen::Vector3d(x(rng), (i % 2 ? -1.2 : 1.2) + 0.02 * u(rng), 0.08 * u(rng));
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

PointCloud addNoiseAndOutliers(PointCloud cloud, double noise_sigma, double outlier_ratio, bool structured) {
    std::mt19937 rng(23);
    std::normal_distribution<double> noise(0.0, noise_sigma);
    for (auto& p : cloud) p.position += Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
    const size_t outliers = static_cast<size_t>(std::round(outlier_ratio * static_cast<double>(cloud.size())));
    std::uniform_real_distribution<double> u(-18.0, 18.0);
    for (size_t i = 0; i < outliers; ++i) {
        PointXYZRGBN p;
        if (structured) {
            p.position = Eigen::Vector3d(8.0 + 0.03 * static_cast<double>(i), -6.0, u(rng) * 0.1);
        } else {
            p.position = Eigen::Vector3d(u(rng), u(rng), u(rng));
        }
        cloud.push_back(p);
    }
    return cloud;
}

PointCloud applyOverlap(PointCloud cloud, double overlap_ratio) {
    overlap_ratio = std::clamp(overlap_ratio, 0.0, 1.0);
    const size_t keep = std::max<size_t>(4, static_cast<size_t>(std::round(overlap_ratio * cloud.size())));
    if (keep < cloud.size()) cloud.resize(keep);
    return cloud;
}

Eigen::Matrix4d perturbation(double rotation_deg, double translation_m) {
    return makeTransform(translation_m, 0.0, 0.0, 0.0, 0.0, rotation_deg * kPi / 180.0);
}

void writeHeader(std::ofstream& csv) {
    csv << "scenario,pair,method,sweep_type,success,failure_reason,initial_rotation_error_deg,"
           "initial_translation_error_m,final_rotation_error_deg,final_translation_error_m,"
           "improvement_ratio,rmse,fitness,inlier_ratio,iterations,runtime_ms,degeneracy_score,"
           "condition_number,geometry_class,lambda0,lambda1,lambda2,linear_ratio,planar_ratio,"
           "rotation_perturbation_deg,translation_perturbation_m,overlap_ratio,noise_sigma,"
           "outlier_ratio,structured_outlier\n";
}

void writeJsonRow(RunContext& ctx, const Row& r) {
    if (!ctx.json_enabled) return;
    if (!ctx.first_json) ctx.json << ",\n";
    ctx.first_json = false;
    ctx.json << "  {\"scenario\":\"" << jsonEscape(r.scenario) << "\",\"pair\":\"" << jsonEscape(r.pair_name)
             << "\",\"method\":\"" << jsonEscape(r.method) << "\",\"sweep_type\":\"" << jsonEscape(r.sweep_type)
             << "\",\"success\":" << (r.success ? "true" : "false")
             << ",\"failure_reason\":\"" << jsonEscape(r.failure_reason) << "\",\"rmse\":" << r.rmse
             << ",\"fitness\":" << r.fitness << ",\"iterations\":" << r.iterations
             << ",\"runtime_ms\":" << r.runtime_ms << "}";
}

void writeRow(RunContext& ctx, const Row& r) {
    ctx.csv << r.scenario << ',' << r.pair_name << ',' << r.method << ',' << r.sweep_type << ','
            << r.success << ',' << r.failure_reason << ',' << r.initial_rotation_error_deg << ','
            << r.initial_translation_error_m << ',' << r.final_rotation_error_deg << ','
            << r.final_translation_error_m << ',' << r.improvement_ratio << ',' << r.rmse << ','
            << r.fitness << ',' << r.inlier_ratio << ',' << r.iterations << ',' << r.runtime_ms << ','
            << r.degeneracy_score << ',' << r.condition_number << ',' << r.geometry_class << ','
            << r.lambda0 << ',' << r.lambda1 << ',' << r.lambda2 << ',' << r.linear_ratio << ','
            << r.planar_ratio << ',' << r.rotation_perturbation_deg << ',' << r.translation_perturbation_m << ','
            << r.overlap_ratio << ',' << r.noise_sigma << ',' << r.outlier_ratio << ','
            << r.structured_outlier << '\n';
    writeJsonRow(ctx, r);
}

Row runOne(const std::string& scenario, const std::string& pair_name, const std::string& sweep_type,
           const std::string& method_name, const RegistrationConfig& cfg, const PointCloud& source,
           const PointCloud& target, const Eigen::Matrix4d& initial, const Eigen::Matrix4d* gt) {
    Row row;
    row.scenario = scenario;
    row.pair_name = pair_name;
    row.sweep_type = sweep_type;
    auto method = methodFor(method_name, cfg);
    row.method = method->name();
    const auto geometry = analyzePointCloudDegeneracy(target);
    row.condition_number = geometry.condition_number;
    row.geometry_class = geometry.geometry_class;
    row.lambda0 = geometry.eigenvalues(0);
    row.lambda1 = geometry.eigenvalues(1);
    row.lambda2 = geometry.eigenvalues(2);
    row.linear_ratio = geometry.linear_ratio;
    row.planar_ratio = geometry.planar_ratio;

    const RegistrationResult result = method->align(source, target, initial);
    row.success = result.converged;
    row.failure_reason = result.failure_reason;
    row.rmse = result.rmse;
    row.fitness = result.fitness;
    row.inlier_ratio = result.fitness;
    row.iterations = result.iterations;
    row.runtime_ms = result.runtime_ms;
    row.degeneracy_score = result.degeneracy_score;

    if (gt) {
        row.initial_rotation_error_deg = rotationErrorDegrees(initial.block<3, 3>(0, 0), gt->block<3, 3>(0, 0));
        row.initial_translation_error_m = (initial.block<3, 1>(0, 3) - gt->block<3, 1>(0, 3)).norm();
        const auto m = evaluateRegistration(result, *gt);
        row.final_rotation_error_deg = m.rotation_error_deg;
        row.final_translation_error_m = m.translation_error_m;
        row.improvement_ratio = improvementRatio(row.initial_rotation_error_deg, row.initial_translation_error_m,
                                                 row.final_rotation_error_deg, row.final_translation_error_m);
    }
    return row;
}

void runSyntheticBenchmark(const YAML::Node& cfg_yaml, RunContext& ctx, const CliOptions& cli) {
    const std::string data_root = cli.data_root_override.empty()
        ? cfg_yaml["data_root"].as<std::string>("data/synthetic")
        : cli.data_root_override;
    const auto methods = methodsFromYaml(cfg_yaml);
    const auto scenarios = cfg_yaml["scenarios"].as<std::vector<std::string>>();
    const RegistrationConfig cfg = configFromYaml(cfg_yaml["registration"]);
    for (const auto& scenario : scenarios) {
        const auto dir = std::filesystem::path(data_root) / scenario;
        const PointCloud source = loadPointCloud((dir / "source.pcd").string());
        const PointCloud target = loadPointCloud((dir / "target.pcd").string());
        const Eigen::Matrix4d gt = loadTransform((dir / "ground_truth.txt").string());
        for (const auto& method : methods) writeRow(ctx, runOne(scenario, scenario, "synthetic", method, cfg, source, target, Eigen::Matrix4d::Identity(), &gt));
    }
}

void runRealPairs(const YAML::Node& cfg_yaml, RunContext& ctx, const std::filesystem::path& config_dir) {
    const auto methods = methodsFromYaml(cfg_yaml);
    const RegistrationConfig cfg = configFromYaml(cfg_yaml["registration"]);
    for (const auto& pair : cfg_yaml["pairs"]) {
        const std::string name = pair["name"].as<std::string>("pair");
        const PointCloud source = loadPointCloud(resolvePath(config_dir, pair["source"].as<std::string>()).string());
        const PointCloud target = loadPointCloud(resolvePath(config_dir, pair["target"].as<std::string>()).string());
        Eigen::Matrix4d initial = Eigen::Matrix4d::Identity();
        if (pair["initial_transform"]) initial = loadTransform(resolvePath(config_dir, pair["initial_transform"].as<std::string>()).string());
        Eigen::Matrix4d gt = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d* gt_ptr = nullptr;
        if (pair["ground_truth"]) {
            gt = loadTransform(resolvePath(config_dir, pair["ground_truth"].as<std::string>()).string());
            gt_ptr = &gt;
        }
        for (const auto& method : methods) writeRow(ctx, runOne("real_pair", name, "real_pair", method, cfg, source, target, initial, gt_ptr));
    }
}

void runInitialPoseSweep(const YAML::Node& cfg_yaml, RunContext& ctx) {
    const auto methods = methodsFromYaml(cfg_yaml);
    const RegistrationConfig cfg = configFromYaml(cfg_yaml["registration"]);
    const auto rotations = cfg_yaml["rotation_degrees"].as<std::vector<double>>();
    const auto translations = cfg_yaml["translation_meters"].as<std::vector<double>>();
    const PointCloud target = makeBaseCloud(cfg_yaml["points"].as<int>(700));
    const Eigen::Matrix4d gt = makeTransform(0.8, -0.4, 0.25, 0.08, -0.04, 0.18);
    const PointCloud source = transformPointCloud(target, gt.inverse());
    for (double rot : rotations) {
        for (double trans : translations) {
            const Eigen::Matrix4d initial = perturbation(rot, trans) * gt;
            for (const auto& method : methods) {
                Row row = runOne("initial_pose_sweep", "synthetic_clean", "initial_pose", method, cfg, source, target, initial, &gt);
                row.rotation_perturbation_deg = rot;
                row.translation_perturbation_m = trans;
                writeRow(ctx, row);
            }
        }
    }
}

void runOverlapSweep(const YAML::Node& cfg_yaml, RunContext& ctx) {
    const auto methods = methodsFromYaml(cfg_yaml);
    const RegistrationConfig cfg = configFromYaml(cfg_yaml["registration"]);
    const auto levels = cfg_yaml["overlap_ratios"].as<std::vector<double>>();
    const PointCloud target = makeBaseCloud(cfg_yaml["points"].as<int>(800));
    const Eigen::Matrix4d gt = makeTransform(0.8, -0.4, 0.25, 0.08, -0.04, 0.18);
    for (double overlap : levels) {
        PointCloud source = transformPointCloud(applyOverlap(target, overlap), gt.inverse());
        for (const auto& method : methods) {
            Row row = runOne("overlap_sweep", "synthetic_partial", "overlap", method, cfg, source, target, Eigen::Matrix4d::Identity(), &gt);
            row.overlap_ratio = overlap;
            writeRow(ctx, row);
        }
    }
}

void runNoiseOutlierSweep(const YAML::Node& cfg_yaml, RunContext& ctx) {
    const auto methods = methodsFromYaml(cfg_yaml);
    const RegistrationConfig cfg = configFromYaml(cfg_yaml["registration"]);
    const auto noise = cfg_yaml["noise_sigmas"].as<std::vector<double>>();
    const auto outliers = cfg_yaml["outlier_ratios"].as<std::vector<double>>();
    const bool structured = cfg_yaml["structured_outlier"].as<bool>(true);
    const PointCloud target = makeBaseCloud(cfg_yaml["points"].as<int>(800));
    const Eigen::Matrix4d gt = makeTransform(0.8, -0.4, 0.25, 0.08, -0.04, 0.18);
    for (double sigma : noise) {
        for (double ratio : outliers) {
            PointCloud source = transformPointCloud(target, gt.inverse());
            source = addNoiseAndOutliers(source, sigma, ratio, structured && ratio > 0.0);
            for (const auto& method : methods) {
                Row row = runOne("noise_outlier_sweep", "synthetic_robustness", "noise_outlier", method, cfg, source, target, Eigen::Matrix4d::Identity(), &gt);
                row.noise_sigma = sigma;
                row.outlier_ratio = ratio;
                row.structured_outlier = structured && ratio > 0.0;
                writeRow(ctx, row);
            }
        }
    }
}

#if defined(REGISTRATION_LAB_ENABLE_PCL_BASELINE) && defined(REGISTRATION_LAB_WITH_PCL)
pcl::PointCloud<pcl::PointXYZ>::Ptr toPclCloud(const PointCloud& cloud) {
    auto out = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());
    out->reserve(cloud.size());
    for (const auto& p : cloud) out->push_back(pcl::PointXYZ(static_cast<float>(p.position.x()), static_cast<float>(p.position.y()), static_cast<float>(p.position.z())));
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    out->is_dense = true;
    return out;
}

Row runPclBaseline(const std::string& baseline_name, const RegistrationConfig& cfg,
                   const PointCloud& source, const PointCloud& target, const Eigen::Matrix4d& gt) {
    Row row;
    row.scenario = "pcl_baseline";
    row.pair_name = "synthetic_clean";
    row.sweep_type = "pcl_baseline";
    row.method = baseline_name;
    const auto geometry = analyzePointCloudDegeneracy(target);
    row.condition_number = geometry.condition_number;
    row.geometry_class = geometry.geometry_class;
    row.lambda0 = geometry.eigenvalues(0);
    row.lambda1 = geometry.eigenvalues(1);
    row.lambda2 = geometry.eigenvalues(2);
    row.linear_ratio = geometry.linear_ratio;
    row.planar_ratio = geometry.planar_ratio;
    row.initial_rotation_error_deg = rotationErrorDegrees(Eigen::Matrix3d::Identity(), gt.block<3, 3>(0, 0));
    row.initial_translation_error_m = gt.block<3, 1>(0, 3).norm();

    const auto src = toPclCloud(source);
    const auto tgt = toPclCloud(target);
    pcl::PointCloud<pcl::PointXYZ> aligned;
    const auto start = std::chrono::steady_clock::now();

    if (baseline_name == "pcl_icp") {
        pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
        icp.setInputSource(src);
        icp.setInputTarget(tgt);
        icp.setMaximumIterations(cfg.max_iterations);
        icp.setMaxCorrespondenceDistance(cfg.max_correspondence_distance);
        icp.setTransformationEpsilon(cfg.transformation_epsilon);
        icp.align(aligned);
        row.success = icp.hasConverged();
        row.rmse = icp.getFitnessScore(cfg.max_correspondence_distance);
        row.fitness = row.success ? 1.0 : 0.0;
        row.inlier_ratio = row.fitness;
        row.iterations = cfg.max_iterations;
        const Eigen::Matrix4f tf = icp.getFinalTransformation();
        row.final_rotation_error_deg = rotationErrorDegrees(tf.block<3, 3>(0, 0).cast<double>(), gt.block<3, 3>(0, 0));
        row.final_translation_error_m = (tf.block<3, 1>(0, 3).cast<double>() - gt.block<3, 1>(0, 3)).norm();
    } else {
        pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
        ndt.setInputSource(src);
        ndt.setInputTarget(tgt);
        ndt.setMaximumIterations(cfg.max_iterations);
        ndt.setResolution(cfg.voxel_size);
        ndt.setTransformationEpsilon(cfg.transformation_epsilon);
        ndt.align(aligned);
        row.success = ndt.hasConverged();
        row.rmse = ndt.getFitnessScore(cfg.max_correspondence_distance);
        row.fitness = row.success ? 1.0 : 0.0;
        row.inlier_ratio = row.fitness;
        row.iterations = ndt.getFinalNumIteration();
        const Eigen::Matrix4f tf = ndt.getFinalTransformation();
        row.final_rotation_error_deg = rotationErrorDegrees(tf.block<3, 3>(0, 0).cast<double>(), gt.block<3, 3>(0, 0));
        row.final_translation_error_m = (tf.block<3, 1>(0, 3).cast<double>() - gt.block<3, 1>(0, 3)).norm();
    }

    const auto end = std::chrono::steady_clock::now();
    row.runtime_ms = std::chrono::duration<double, std::milli>(end - start).count();
    row.failure_reason = row.success ? "" : "pcl_not_converged";
    row.improvement_ratio = improvementRatio(row.initial_rotation_error_deg, row.initial_translation_error_m,
                                             row.final_rotation_error_deg, row.final_translation_error_m);
    return row;
}
#endif
void runPclBaselineComparison(const YAML::Node& cfg_yaml, RunContext& ctx) {
    const auto methods = methodsFromYaml(cfg_yaml);
    const RegistrationConfig cfg = configFromYaml(cfg_yaml["registration"]);
    const PointCloud target = makeBaseCloud(cfg_yaml["points"].as<int>(600));
    const Eigen::Matrix4d gt = makeTransform(0.6, -0.2, 0.15, 0.04, -0.02, 0.12);
    const PointCloud source = transformPointCloud(target, gt.inverse());
    for (const auto& method : methods) {
        writeRow(ctx, runOne("pcl_baseline", "synthetic_clean", "pcl_baseline", method, cfg, source, target, Eigen::Matrix4d::Identity(), &gt));
    }
#if defined(REGISTRATION_LAB_ENABLE_PCL_BASELINE) && defined(REGISTRATION_LAB_WITH_PCL)
    writeRow(ctx, runPclBaseline("pcl_icp", cfg, source, target, gt));
    writeRow(ctx, runPclBaseline("pcl_ndt", cfg, source, target, gt));
#endif
}

CliOptions parseCli(int argc, char** argv) {
    CliOptions cli;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) cli.config_path = argv[++i];
        else if (arg == "--data" && i + 1 < argc) cli.data_root_override = argv[++i];
        else if (arg == "--output" && i + 1 < argc) cli.out_csv_override = argv[++i];
        else if (arg == "--json" && i + 1 < argc) cli.out_json_override = argv[++i];
        else if (arg == "--help" || arg == "-h") {
            std::cout << "usage: run_benchmark [--config config.yaml] [--data data/synthetic] [--output results/file.csv] [--json results/file.json]\n";
            std::exit(0);
        } else if (arg.rfind("--", 0) == 0) {
            throw std::runtime_error("unknown argument: " + arg);
        } else {
            cli.config_path = arg;
        }
    }
    return cli;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const CliOptions cli = parseCli(argc, argv);
        const YAML::Node cfg_yaml = YAML::LoadFile(cli.config_path);
        const std::filesystem::path config_dir = std::filesystem::absolute(std::filesystem::path(cli.config_path)).parent_path();
        const std::string experiment = cfg_yaml["experiment"].as<std::string>("synthetic_benchmark");
        const std::string out_csv = cli.out_csv_override.empty()
            ? cfg_yaml["output_csv"].as<std::string>("results/benchmark.csv")
            : cli.out_csv_override;
        std::string out_json = cli.out_json_override.empty()
            ? cfg_yaml["output_json"].as<std::string>("")
            : cli.out_json_override;
        if (experiment == "synthetic_benchmark" && out_json.empty()) out_json = "results/benchmark.json";
        if (!cli.out_csv_override.empty() && cli.out_json_override.empty() && experiment == "synthetic_benchmark") {
            out_json = (std::filesystem::path(out_csv).parent_path() / "benchmark.json").string();
        }
        std::filesystem::create_directories(std::filesystem::path(out_csv).parent_path());

        RunContext ctx;
        ctx.csv.open(out_csv);
        if (!ctx.csv) throw std::runtime_error("failed to write CSV: " + out_csv);
        writeHeader(ctx.csv);
        if (!out_json.empty()) {
            std::filesystem::create_directories(std::filesystem::path(out_json).parent_path());
            ctx.json.open(out_json);
            if (!ctx.json) throw std::runtime_error("failed to write JSON: " + out_json);
            ctx.json_enabled = true;
            ctx.json << "[\n";
        }

        if (experiment == "synthetic_benchmark") runSyntheticBenchmark(cfg_yaml, ctx, cli);
        else if (experiment == "real_pairs") runRealPairs(cfg_yaml, ctx, config_dir);
        else if (experiment == "initial_pose_sweep") runInitialPoseSweep(cfg_yaml, ctx);
        else if (experiment == "overlap_sweep") runOverlapSweep(cfg_yaml, ctx);
        else if (experiment == "noise_outlier_sweep") runNoiseOutlierSweep(cfg_yaml, ctx);
        else if (experiment == "pcl_baseline_comparison") runPclBaselineComparison(cfg_yaml, ctx);
        else throw std::runtime_error("unknown experiment: " + experiment);

        if (ctx.json_enabled) ctx.json << "\n]\n";
        std::cout << "wrote " << out_csv;
        if (ctx.json_enabled) std::cout << " and " << out_json;
        std::cout << '\n';
    } catch (const std::exception& e) {
        std::cerr << "benchmark failed: " << e.what() << '\n';
        return 1;
    }
    return 0;
}