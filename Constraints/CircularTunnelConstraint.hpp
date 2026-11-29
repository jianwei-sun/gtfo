#pragma once

#include <Eigen/Core>

namespace gtfo { namespace constraints {
// Smooth clearance for a circular tube: positive inside, zero at distance R.
// offset and its time derivatives include the closest-centerline projection.
// CARG uses v=-h', a=-h'', j=gamma.dot(qjerk)+beta=-h'''.
template<typename Constraint, typename Jacobian>
void setCircularClearance(Constraint& c, double radius,
    const Eigen::Vector3d& offset, const Eigen::Vector3d& velocity,
    const Eigen::Vector3d& acceleration, const Eigen::Vector3d& jerk_drift,
    const Eigen::Matrix3d& projection_derivative, const Jacobian& jacobian) {
    c.clearance_ = (radius * radius - offset.squaredNorm()) / (2.0 * radius);
    c.velocity_ = offset.dot(velocity) / radius;
    c.acceleration_ = (velocity.squaredNorm() + offset.dot(acceleration)) / radius;
    c.gamma_ = jacobian.transpose() * projection_derivative.transpose() * offset / radius;
    c.beta_ = (3.0 * velocity.dot(acceleration) + offset.dot(jerk_drift)) / radius;
}
} } // namespace gtfo::constraints
