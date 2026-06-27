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

TEST(RegistrationMetrics, ZeroErrorForIdenticalTransforms) {
    RegistrationResult result;
    result.transformation = makeTransform(0.2, -0.1, 0.3, 0.05, -0.02, 0.1);
    const auto metrics = evaluateRegistration(result, result.transformation);

    EXPECT_NEAR(metrics.rotation_error_deg, 0.0, 1e-9);
    EXPECT_NEAR(metrics.translation_error_m, 0.0, 1e-12);
}

TEST(RegistrationMetrics, KnownRotationAndTranslationError) {
    RegistrationResult result;
    result.transformation = makeTransform(0.0, 0.0, 0.0, 0.0, 0.0, 10.0 * 3.14159265358979323846 / 180.0);
    const Eigen::Matrix4d gt = makeTransform(0.3, 0.4, 0.0, 0.0, 0.0, 0.0);
    const auto metrics = evaluateRegistration(result, gt);

    EXPECT_NEAR(metrics.rotation_error_deg, 10.0, 1e-9);
    EXPECT_NEAR(metrics.translation_error_m, 0.5, 1e-12);
}
