#pragma once

#include "registration/base_registration.hpp"

namespace registration_lab {

class PointToPlaneICP final : public RegistrationMethod {
public:
    explicit PointToPlaneICP(const RegistrationConfig& config);
    std::string name() const override;
    RegistrationResult align(const PointCloud& source,
                             const PointCloud& target,
                             const Eigen::Matrix4d& initial_guess) override;
};

void estimateNormals(PointCloud& cloud, int k);

}  // namespace registration_lab

