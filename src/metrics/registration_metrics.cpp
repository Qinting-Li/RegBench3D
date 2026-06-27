#include "metrics/registration_metrics.hpp"

#include <algorithm>
#include <cmath>

namespace registration_lab {

double rotationErrorDegrees(const Eigen::Matrix3d& estimated,
                            const Eigen::Matrix3d& ground_truth) {
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    const Eigen::Matrix3d delta = ground_truth.transpose() * estimated;
    const double trace = std::clamp((delta.trace() - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(trace) * kRadToDeg;
}

RegistrationMetrics evaluateRegistration(const RegistrationResult& result,
                                         const Eigen::Matrix4d& ground_truth) {
    RegistrationMetrics metrics;
    metrics.rotation_error_deg = rotationErrorDegrees(result.transformation.block<3, 3>(0, 0),
                                                      ground_truth.block<3, 3>(0, 0));
    metrics.translation_error_m =
        (result.transformation.block<3, 1>(0, 3) - ground_truth.block<3, 1>(0, 3)).norm();
    metrics.rmse = result.rmse;
    metrics.fitness = result.fitness;
    metrics.iterations = result.iterations;
    metrics.runtime_ms = result.runtime_ms;
    metrics.degeneracy_score = result.degeneracy_score;
    metrics.converged = result.converged;
    metrics.failure_reason = result.failure_reason;
    return metrics;
}

}  // namespace registration_lab

