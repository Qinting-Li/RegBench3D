#pragma once

#include "registration/base_registration.hpp"

namespace registration_lab {

struct RegistrationMetrics {
    double rotation_error_deg = 0.0;
    double translation_error_m = 0.0;
    double rmse = 0.0;
    double fitness = 0.0;
    int iterations = 0;
    double runtime_ms = 0.0;
    double degeneracy_score = 0.0;
    bool converged = false;
    std::string failure_reason;
};

RegistrationMetrics evaluateRegistration(const RegistrationResult& result,
                                         const Eigen::Matrix4d& ground_truth);

double rotationErrorDegrees(const Eigen::Matrix3d& estimated,
                            const Eigen::Matrix3d& ground_truth);

}  // namespace registration_lab

