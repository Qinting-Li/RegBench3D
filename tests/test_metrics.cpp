#include "metrics/registration_metrics.hpp"
#include "utils/transform_utils.hpp"

#include <gtest/gtest.h>

using namespace registration_lab;

TEST(RegistrationMetrics, ReportsPoseError) {
    RegistrationResult result;
    result.transformation = makeTransform(1.0, 0.0, 0.0, 0.0, 0.0, 0.1);
    const Eigen::Matrix4d gt = Eigen::Matrix4d::Identity();

    const auto metrics = evaluateRegistration(result, gt);
    EXPECT_GT(metrics.rotation_error_deg, 5.0);
    EXPECT_NEAR(metrics.translation_error_m, 1.0, 1e-9);
}

