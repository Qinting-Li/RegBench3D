#pragma once

#include <Eigen/Dense>

namespace registration_lab {

double conditionNumber(const Eigen::MatrixXd& matrix);
double hessianDegeneracyScore(const Eigen::MatrixXd& hessian);

}  // namespace registration_lab

