#pragma once

#include "registration/base_registration.hpp"

namespace registration_lab {

class GeneralizedICP final : public RegistrationMethod {
public:
    explicit GeneralizedICP(const RegistrationConfig& config);
    std::string name() const override;
    RegistrationResult align(const PointCloud& source,
                             const PointCloud& target,
                             const Eigen::Matrix4d& initial_guess) override;
};

}  // namespace registration_lab

