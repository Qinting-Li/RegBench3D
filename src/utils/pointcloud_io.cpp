#include "utils/pointcloud_io.hpp"

#include <array>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace registration_lab {
namespace {

std::string extensionOf(const std::string& path) {
    auto ext = std::filesystem::path(path).extension().string();
    for (auto& ch : ext) ch = static_cast<char>(std::tolower(ch));
    return ext;
}

PointCloud loadAsciiXYZ(const std::string& path, bool skip_header) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("failed to open point cloud: " + path);

    PointCloud cloud;
    std::string line;
    bool data = !skip_header;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        if (!data) {
            if (line.rfind("DATA", 0) == 0 || line == "end_header") data = true;
            continue;
        }
        std::istringstream ss(line);
        PointXYZRGBN p;
        ss >> p.position.x() >> p.position.y() >> p.position.z();
        if (!ss) continue;
        double r = 0.0, g = 0.0, b = 0.0;
        if (ss >> r >> g >> b) {
            p.color = Eigen::Vector3d(r, g, b);
            if (p.color.maxCoeff() > 1.0) p.color /= 255.0;
            p.has_color = true;
        }
        cloud.push_back(p);
    }
    return cloud;
}

PointCloud loadKittiBin(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("failed to open KITTI bin: " + path);
    PointCloud cloud;
    std::array<float, 4> record{};
    while (in.read(reinterpret_cast<char*>(record.data()), sizeof(float) * record.size())) {
        PointXYZRGBN p;
        p.position = Eigen::Vector3d(record[0], record[1], record[2]);
        p.intensity = record[3];
        p.has_intensity = true;
        cloud.push_back(p);
    }
    return cloud;
}

}  // namespace

PointCloudFileFormat pointCloudFileFormat(const std::string& path) {
    const auto ext = extensionOf(path);
    if (ext == ".bin") return PointCloudFileFormat::KittiBin;
    if (ext == ".pcd") return PointCloudFileFormat::Pcd;
    if (ext == ".ply") return PointCloudFileFormat::Ply;
    if (ext == ".xyz" || ext == ".txt" || ext == ".csv") return PointCloudFileFormat::XyzText;
    return PointCloudFileFormat::Unknown;
}

PointCloud loadPointCloud(const std::string& path) {
    switch (pointCloudFileFormat(path)) {
        case PointCloudFileFormat::KittiBin:
            return loadKittiBin(path);
        case PointCloudFileFormat::Pcd:
        case PointCloudFileFormat::Ply:
            return loadAsciiXYZ(path, true);
        case PointCloudFileFormat::XyzText:
            return loadAsciiXYZ(path, false);
        case PointCloudFileFormat::Unknown:
            break;
    }
    const auto ext = extensionOf(path);
    throw std::runtime_error("unsupported point cloud extension: " + ext);
}

void savePointCloud(const std::string& path, const PointCloud& cloud) {
    std::ofstream out(path);
    if (!out) throw std::runtime_error("failed to write point cloud: " + path);

    bool has_color = false;
    for (const auto& p : cloud) has_color = has_color || p.has_color;

    if (has_color) {
        out << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z r g b\nSIZE 4 4 4 4 4 4\n";
        out << "TYPE F F F F F F\nCOUNT 1 1 1 1 1 1\nWIDTH " << cloud.size() << "\nHEIGHT 1\n";
    } else {
        out << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n";
        out << "TYPE F F F\nCOUNT 1 1 1\nWIDTH " << cloud.size() << "\nHEIGHT 1\n";
    }
    out << "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << cloud.size() << "\nDATA ascii\n";
    for (const auto& p : cloud) {
        out << p.position.x() << ' ' << p.position.y() << ' ' << p.position.z();
        if (has_color) out << ' ' << p.color.x() << ' ' << p.color.y() << ' ' << p.color.z();
        out << '\n';
    }
}

void saveTransform(const std::string& path, const Eigen::Matrix4d& transform) {
    std::ofstream out(path);
    if (!out) throw std::runtime_error("failed to write transform: " + path);
    out << transform << '\n';
}

Eigen::Matrix4d loadTransform(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("failed to read transform: " + path);
    Eigen::Matrix4d transform;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) in >> transform(r, c);
    }
    if (!in) throw std::runtime_error("invalid transform matrix: " + path);
    return transform;
}

}  // namespace registration_lab