#pragma once

#include "registration/base_registration.hpp"

#include <Eigen/Dense>
#include <string>

namespace registration_lab {

struct GeometryDegeneracyInfo {
    Eigen::Vector3d eigenvalues = Eigen::Vector3d::Zero();
    double linear_ratio = 0.0;
    double planar_ratio = 0.0;
    double condition_number = 0.0;
    double degeneracy_score = 0.0;
    std::string geometry_class = "sparse";
};

double conditionNumber(const Eigen::MatrixXd& matrix);
double hessianDegeneracyScore(const Eigen::MatrixXd& hessian);
GeometryDegeneracyInfo analyzePointCloudDegeneracy(const PointCloud& cloud);

}  // namespace registration_lab
