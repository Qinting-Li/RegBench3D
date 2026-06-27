#include "metrics/degeneracy_metrics.hpp"

#include <algorithm>
#include <limits>

namespace registration_lab {

double conditionNumber(const Eigen::MatrixXd& matrix) {
    if (matrix.rows() == 0 || matrix.cols() == 0) {
        return std::numeric_limits<double>::infinity();
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(matrix);
    const auto values = svd.singularValues();
    if (values.size() == 0 || values(values.size() - 1) < 1e-12) {
        return std::numeric_limits<double>::infinity();
    }
    return values(0) / values(values.size() - 1);
}

double hessianDegeneracyScore(const Eigen::MatrixXd& hessian) {
    const double cond = conditionNumber(hessian);
    if (!std::isfinite(cond)) {
        return 1.0;
    }
    return std::min(1.0, std::log10(std::max(1.0, cond)) / 12.0);
}

}  // namespace registration_lab

