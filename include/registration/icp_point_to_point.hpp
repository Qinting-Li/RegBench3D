#pragma once

#include "registration/base_registration.hpp"

namespace registration_lab {

class PointToPointICP final : public RegistrationMethod {
public:
    explicit PointToPointICP(const RegistrationConfig& config);
    std::string name() const override;
    RegistrationResult align(const PointCloud& source,
                             const PointCloud& target,
                             const Eigen::Matrix4d& initial_guess) override;
};

Eigen::Matrix4d estimateRigidTransformSVD(const std::vector<Eigen::Vector3d>& source,
                                          const std::vector<Eigen::Vector3d>& target);

}  // namespace registration_lab

