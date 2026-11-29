#pragma once
#include <Eigen/Core>

namespace gtfo { namespace constraints {
// h is clearance; velocity=-h', acceleration=-h'', gamma*u+beta=-h'''.
// Shared geometry data for strict and elastic capture governors.
template<unsigned N, typename Scalar=double>
struct CaptureConstraint {
    using Vector=Eigen::Matrix<Scalar,N,1>;
    Scalar clearance_;
    Scalar velocity_;
    Scalar acceleration_;
    Vector gamma_;
    Scalar beta_;
    CaptureConstraint():clearance_(0),velocity_(0),acceleration_(0),gamma_(Vector::Zero()),beta_(0){}
};
} } // namespace gtfo::constraints
