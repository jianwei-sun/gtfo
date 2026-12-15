// Standalone regression: no robot, Qt, hardware or Python runtime required.
#include "../Constraints/CARG.hpp"
#include <iostream>
#include <stdexcept>

using Governor = gtfo::constraints::CARG<2, 3>;
using Vector = Governor::VirtualVector;
struct Model : gtfo::DynamicsBase<2> { void PropagateDynamics(const Vector&) override {} };
static void require(bool value, const char* message) {
    if(!value) throw std::runtime_error(message);
}
int main() {
    try {
        constexpr double dt = .001;
        Model model;
        Governor governor(dt);
        governor.SetNonlinearCaptureConstraint(true);
        governor.SetVirtualDynamics(&model);
        // With no geometry, preserve the acceleration objective and lock joint 1.
        Vector limits; limits << OSQP_INFTY, 0;
        governor.SetVirtualJerkLimits(limits);
        Vector nominal; nominal << .2, 3.;
        model.SetState(Vector::Zero(), Vector::Zero(), nominal);
        require(governor.TryUpdateVirtualState(dt), "unconstrained projection failed");
        require(std::abs(model.GetAcceleration()(0)-.2) < 1e-8, "wrong nominal objective");
        require(model.GetAcceleration()(1)==0, "locked joint changed");

        // Slide tangentially along an exact planar capture boundary for 1 second.
        model.SetState(Vector::Zero(), (Vector()<<0.,.1).finished(), Vector::Zero());
        governor.SetVirtualDynamics(&model);
        governor.SetVirtualJerkLimits(Vector::Constant(OSQP_INFTY));
        governor.AddConstraint([](auto& c,const auto& q,const auto& v,const auto& a){
            c.clearance_ = -q(0); c.velocity_ = v(0); c.acceleration_ = a(0);
            c.gamma_ << 1,0;
        }, 1., 10., .0001);
        for(int k=1; k<=1000; ++k){
            const auto q = model.GetPosition(), v = model.GetVelocity();
            model.SetState(q,v,(Vector()<<.01,0.).finished());
            require(governor.TryUpdateVirtualState(k*dt), "planar sliding failed");
            const auto a = model.GetAcceleration();
            const double g = -model.GetPosition()(0) - gtfo::ComputeCaptureDistance(
                model.GetVelocity()(0),a(0),1.,10.).distance_;
            require(g>=-1e-9, "endpoint left capture set");
            require(std::abs(a(0))<=1.+1e-8, "acceleration violated");
            require(std::abs(governor.GetJerk()(0))<=10.+1e-7, "jerk violated");
        }
        require(std::abs(model.GetPosition()(1)-.1)<1e-10, "tangential motion blocked");

        // A second, unreachable face must be checked even if other faces are safe.
        governor.AddConstraint([](auto& c,const auto&,const auto&,const auto&){
            c.clearance_ = -.1;
        },1.,10.);
        const auto accepted_acceleration = governor.GetAcceleration();
        const auto accepted_jerk = governor.GetJerk();
        const auto candidate_position = model.GetPosition();
        const auto candidate_velocity = model.GetVelocity();
        model.SetState(candidate_position,candidate_velocity,nominal);
        require(!governor.TryUpdateVirtualState(1.001), "infeasible face accepted");
        require(model.GetPosition()==candidate_position && model.GetAcceleration()==nominal,
            "failed solve modified nominal candidate");
        require(governor.GetAcceleration()==accepted_acceleration && governor.GetJerk()==accepted_jerk,
            "failed solve modified governed history");
        std::cout << "PASS: nominal objective, joint locking, 1000 boundary steps, all-face rejection, failure atomicity\n";
    } catch(const std::exception& e){ std::cerr << e.what() << '\n'; return 1; }
}
