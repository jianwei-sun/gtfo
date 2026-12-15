//----------------------------------------------------------------------------------------------------
// File: CARG.hpp
// Desc: Capture-admissible reference governor
//----------------------------------------------------------------------------------------------------
#pragma once

// Standard libraries includes
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <stdexcept>

// Third-party dependencies
#include <Eigen/Dense>

// Project-specific
#include "../Core/Models/DynamicsBase.hpp"
#include "../Core/Utils/ClosestVector.hpp"
#include "../Core/Utils/CaptureDistance.hpp"
#include "CaptureConstraint.hpp"
#include "SoftDerivativeProjection.hpp"
#include "SoftCaptureProjection.hpp"

namespace gtfo{
namespace constraints{

template<unsigned VirtualDimension, unsigned MaxConstraints, typename Scalar = double>
class CARG{
public:
    static_assert(VirtualDimension >= 1, "VirtualDimension must be at least 1");
    static_assert(MaxConstraints >= 1, "MaxConstraints must be at least 1");

    // Reserve five rows per geometric constraint: a zero-authority capture
    // row, the combined normal-jerk interval, an endpoint acceleration row, and the positive-
    // part transition's zero-branch row, and an endpoint capture-margin row.
    static constexpr unsigned NumSolverConstraints = 5 * MaxConstraints;

    using VirtualVector = Eigen::Matrix<Scalar, VirtualDimension, 1>;
    using ConstraintMatrix = Eigen::Matrix<Scalar, NumSolverConstraints, VirtualDimension>;
    using ConstraintVector = Eigen::Matrix<Scalar, NumSolverConstraints, 1>;
    using SolverDiagnostics = typename ClosestVector<VirtualDimension, NumSolverConstraints, Scalar>::Diagnostics;
    struct SolveAttempt {
        unsigned pass;
        Scalar margin_rate;
        bool restarted;
        bool input_box_repaired = false;
        VirtualVector evaluated_jerk = VirtualVector::Zero();
        SolverDiagnostics qp;
        std::array<bool, MaxConstraints> active{}, acceleration_cut{}, capture_cut{}, endpoint_checked{};
        std::array<Scalar, MaxConstraints> endpoint_acceleration{}, endpoint_margin{};
    };
    static constexpr unsigned MaxDiagnosticAttempts = 2 * (MaxConstraints + 13);
    void EnableDiagnostics(bool enable) { diagnostics_enabled_ = enable; diagnostic_count_ = 0; }
    unsigned GetDiagnosticCount() const { return diagnostic_count_; }
    const SolveAttempt& GetDiagnosticAttempt(unsigned index) const {
        assert(index < diagnostic_count_);
        return diagnostic_attempts_[index];
    }
    const char* GetDiagnosticFailureReason() const { return diagnostic_failure_reason_; }
    // Optional acceleration barrier, independent of capture activation:
    // -k*(a_bar+a) <= gamma'u+beta <= k*(a_bar-a).
    // Zero disables it for backward compatibility. Keep k*dt <= 1 so the
    // frozen-geometry Euler prediction also stays within the original limits.
    void SetAccelerationMarginRate(Scalar rate){
        if(!std::isfinite(rate) || rate < 0)
            throw std::invalid_argument("Invalid acceleration margin rate");
        acceleration_margin_rate_ = rate;
    }
    Scalar GetEffectiveAccelerationMarginRate() const {
        return std::min(acceleration_margin_rate_, Scalar(1)/dt_);
    }

    enum class UpdateStatus { NotRun, Success, NoModel, SolverFailure };

    UpdateStatus GetUpdateStatus() const{ return update_status_; }
    c_int GetSolveStatus() const {
        if(soft_capture_)return static_cast<c_int>(soft_capture_solver_.GetSolveStatus());
        return soft_derivatives_ ? soft_solver_.GetSolveStatus() : solver_.GetSolveStatus();
    }
    const char* GetSolverBackend() const {return soft_capture_?"soft_capture_box":"osqp";}
    // Default remains the historical hard-derivative behavior for library users.
    void SetSoftDerivativeLimits(bool enabled, Scalar acceleration_weight=1, Scalar jerk_weight=1) {
        soft_solver_.SetWeights(acceleration_weight,jerk_weight);
        soft_capture_solver_.SetDerivativeWeights(acceleration_weight,jerk_weight);
        soft_derivatives_=enabled;
    }
    // Explicit opt-in; the historical hard-capture path remains the default.
    // Requires soft derivative targets and a positive capture margin rate.
    void SetSoftCaptureLimits(bool enabled,Scalar capture_weight=1000,
                              Scalar recovery_weight=1,Scalar recovery_rate=10) {
        soft_capture_solver_.SetCaptureWeights(capture_weight,recovery_weight,recovery_rate);
        soft_capture_=enabled;clearance_recovery_rate_=recovery_rate;
    }
    bool SoftCaptureEnabled() const {return soft_capture_;}
    void SetCaptureClearanceScale(unsigned i,Scalar scale) {
        if(i>=MaxConstraints||!(scale>0)||!std::isfinite(scale))
            throw std::invalid_argument("Invalid capture clearance scale");
        capture_clearance_scale_[i]=scale;
    }
    struct CaptureSlack {Scalar margin_rate=0,clearance_recovery=0,endpoint_margin=0;};
    const CaptureSlack& GetCaptureSlack(unsigned i) const {
        assert(i<number_of_constraints_);return capture_slack_[i];
    }
    Scalar GetSoftCaptureProjectedGradient() const {return soft_capture_solver_.GetProjectedGradient();}
    unsigned GetSoftCaptureIterations() const {return soft_capture_solver_.GetIterations();}
    struct DerivativeSlack {
        Scalar predicted_acceleration=0, predicted_jerk=0;
        Scalar endpoint_acceleration=0, endpoint_jerk=0;
    };
    // Last evaluated local prediction and actual endpoint excess, in physical
    // clearance units. Endpoint excess is diagnostic, not a rejection in soft mode.
    const DerivativeSlack& GetDerivativeSlack(unsigned i) const {
        assert(i<number_of_constraints_); return derivative_slack_[i];
    }
    // Optional exponential barrier: dot(g) >= -rate*g.
    // Zero retains the original nondecreasing-margin policy.
    void SetCaptureMarginRate(Scalar rate){
        if(!std::isfinite(rate) || rate < 0) throw std::invalid_argument("Invalid capture margin rate");
        capture_margin_rate_ = rate;
    }
    bool SetSolverTolerances(const Scalar& absolute, const Scalar& relative, c_int max_iterations){
        const bool hard_ok=solver_.SetSolverTolerances(absolute, relative, max_iterations);
        const bool soft_ok=soft_solver_.SetSolverTolerances(absolute, relative, max_iterations);
        return hard_ok && soft_ok;
    }

    using Constraint = CaptureConstraint<VirtualDimension, Scalar>;

    struct ConstraintStatus{
        Scalar capture_distance_;
        Scalar capture_margin_;
        Scalar predicted_capture_margin_;
        bool active_;

        ConstraintStatus()
            :   capture_distance_(0),
                capture_margin_(0),
                predicted_capture_margin_(0),
                active_(false)
        {}
    };

    // Static geometry.
    using ConstraintUpdater =
        std::function<void(
            Constraint&,
            const VirtualVector&,
            const VirtualVector&,
            const VirtualVector&)>;

    // Time-varying geometry. The last argument is the evaluation time.
    using TimeVaryingConstraintUpdater =
        std::function<void(
            Constraint&,
            const VirtualVector&,
            const VirtualVector&,
            const VirtualVector&,
            const Scalar&)>;

    explicit CARG(const Scalar& dt)
        :   dt_(dt),
            model_ptr_(nullptr),
            old_position_(VirtualVector::Zero()),
            old_velocity_(VirtualVector::Zero()),
            old_acceleration_(VirtualVector::Zero()),
            jerk_(VirtualVector::Zero()),
            number_of_constraints_(0)
    {
        assert(dt_ > 0);
        capture_clearance_scale_.fill(Scalar(1));
    }

    void SetVirtualDynamics(
        DynamicsBase<VirtualDimension, Scalar>* model_ptr,
        const VirtualVector& initial_acceleration = VirtualVector::Zero())
    {
        assert(model_ptr);

        model_ptr_ = model_ptr;
        old_position_ = model_ptr_->GetPosition();
        old_velocity_ = model_ptr_->GetVelocity();
        old_acceleration_ = initial_acceleration;
        jerk_.setZero();
        update_status_ = UpdateStatus::NotRun;
    }

    // Add a static geometric constraint.
    void AddConstraint(
        const ConstraintUpdater& updater,
        const Scalar& max_acceleration,
        const Scalar& max_jerk,
        const Scalar& activation_tolerance = 0.0)
    {
        assert(static_cast<bool>(updater));

        AddTimeVaryingConstraint(
            [updater](
                Constraint& constraint,
                const VirtualVector& position,
                const VirtualVector& velocity,
                const VirtualVector& acceleration,
                const Scalar&)
            {
                updater(constraint, position, velocity, acceleration);
            },
            max_acceleration,
            max_jerk,
            activation_tolerance);
    }

    // Add a geometric constraint whose clearance geometry varies with time.
    void AddTimeVaryingConstraint(
        const TimeVaryingConstraintUpdater& updater,
        const Scalar& max_acceleration,
        const Scalar& max_jerk,
        const Scalar& activation_tolerance = 0.0)
    {
        assert(number_of_constraints_ < MaxConstraints);
        assert(static_cast<bool>(updater));
        assert(max_acceleration > 0);
        assert(max_jerk > 0);
        assert(activation_tolerance >= 0);

        ConstraintData& data = constraints_[number_of_constraints_++];
        data.updater_ = updater;
        data.max_acceleration_ = max_acceleration;
        data.max_jerk_ = max_jerk;
        data.activation_tolerance_ = activation_tolerance;
    }

    void ClearConstraints(void){
        number_of_constraints_ = 0;
    }

    // Generalized jerk bounds: -u_bar <= u <= u_bar.
    void SetVirtualJerkLimits(const VirtualVector& max_jerk){
        for(unsigned i = 0; i < VirtualDimension; ++i){
            assert(max_jerk(i) >= 0);
            solver_.SetDimensionBounds(i, -max_jerk(i), max_jerk(i));
        }
        virtual_jerk_limits_ = max_jerk;
    }

    // Componentwise reference acceleration bounds, independent of geometry.
    // The default is unbounded for existing library users. During each update,
    // -a_bar <= old_acceleration + dt*u <= a_bar is imposed inside the QP.
    void SetVirtualAccelerationLimits(const VirtualVector& max_acceleration){
        if(!max_acceleration.allFinite() || (max_acceleration.array() <= 0).any())
            throw std::invalid_argument("Invalid virtual acceleration limits");
        virtual_acceleration_limits_ = max_acceleration;
    }

    const VirtualVector& GetVirtualAccelerationLimits() const {
        return virtual_acceleration_limits_;
    }

    // Call after the admittance model has generated the current nominal candidate at current_time.
    void UpdateVirtualState(const Scalar& current_time){
        if(!TryUpdateVirtualState(current_time) && update_status_ == UpdateStatus::SolverFailure)
            throw std::runtime_error("CARG: QP failed; nominal reference left unchanged and not accepted");
    }

    // Nonthrowing solver-failure path. On solver failure, leave the model's nominal
    // reference untouched and retain the previous accepted state and jerk internally.
    // The nominal reference is NOT accepted or certified by CARG. The caller must
    // handle failure before the next control step; retrying this update uses the same
    // current_time and previous accepted state.
    bool TryUpdateVirtualState(const Scalar& current_time){
        diagnostic_count_ = 0;
        diagnostic_failure_reason_ = "none";
        if(!model_ptr_){
            diagnostic_failure_reason_ = "no_model";
            update_status_ = UpdateStatus::NoModel;
            return false;
        }

        // Current unconstrained admittance candidate at k.
        const VirtualVector nominal_position = model_ptr_->GetPosition();
        const VirtualVector nominal_velocity = model_ptr_->GetVelocity();
        const VirtualVector nominal_acceleration = model_ptr_->GetAcceleration();

        // Constant joint jerk makes joint acceleration affine throughout the
        // interval. Bounding both the accepted initial state and the endpoint
        // therefore bounds the complete interval, not only its last sample.
        VirtualVector input_lower, input_upper;
        for(unsigned j = 0; j < VirtualDimension; ++j){
            Scalar lower = -virtual_jerk_limits_[j];
            Scalar upper = virtual_jerk_limits_[j];
            if(virtual_acceleration_limits_[j] < OSQP_INFTY){
                if(!std::isfinite(old_acceleration_[j]) ||
                   std::abs(old_acceleration_[j]) > virtual_acceleration_limits_[j] + Scalar(1e-8)){
                    update_status_ = UpdateStatus::SolverFailure;
                    diagnostic_failure_reason_ = "initial_joint_acceleration_limit";
                    return false;
                }
                lower = std::max(lower, (-virtual_acceleration_limits_[j]-old_acceleration_[j])/dt_);
                upper = std::min(upper, ( virtual_acceleration_limits_[j]-old_acceleration_[j])/dt_);
            }
            if(lower > upper){
                update_status_ = UpdateStatus::SolverFailure;
                diagnostic_failure_reason_ = "joint_acceleration_jerk_conflict";
                return false;
            }
            // These bounds persist across every geometric correction/retry.
            solver_.SetDimensionBounds(j, lower, upper);
            input_lower[j] = lower;
            input_upper[j] = upper;
        }

        if(soft_capture_) {
            if(!soft_derivatives_||!(capture_margin_rate_>0)) {
                update_status_=UpdateStatus::SolverFailure;
                diagnostic_failure_reason_="invalid_soft_capture_configuration";
                return false;
            }
            return trySoftCapture(current_time,nominal_position,nominal_velocity,
                                  nominal_acceleration,input_lower,input_upper);
        }

        // A projection for one boundary can endanger another boundary that
        // was safe under the nominal command. Grow the active set from the
        // governed candidate before committing any state. Every retry adds
        // at least one constraint. Endpoint corrections also have a fixed budget.
        std::array<bool, MaxConstraints> additionally_active{};
        std::array<bool, MaxConstraints> acceleration_cut{};
        std::array<VirtualVector, MaxConstraints> acceleration_gradient;
        std::array<Scalar, MaxConstraints> acceleration_offset{};
        std::array<bool, MaxConstraints> capture_cut{};
        std::array<VirtualVector, MaxConstraints> capture_gradient;
        std::array<Scalar, MaxConstraints> capture_offset{};
        Scalar margin_rate = capture_margin_rate_;
        // Reserve bounded retries for nonlinear endpoint acceleration correction.
        for(unsigned pass = 0; pass <= number_of_constraints_ + 12; ++pass){
            soft_solver_.ClearTargets();
            ConstraintMatrix constraint_matrix = ConstraintMatrix::Zero();
            ConstraintVector lower_bound =
                ConstraintVector::Constant(-OSQP_INFTY);
            ConstraintVector upper_bound =
                ConstraintVector::Constant(OSQP_INFTY);

            const Scalar old_time = current_time - dt_;

            for(unsigned i = 0; i < number_of_constraints_; ++i){
                Constraint old_constraint;
                Constraint nominal_constraint;

                // Previous accepted governed state at k-1 and its geometry.
                constraints_[i].updater_(
                    old_constraint,
                    old_position_,
                    old_velocity_,
                    old_acceleration_,
                    old_time);

                // Current unconstrained candidate at k and its geometry.
                constraints_[i].updater_(
                    nominal_constraint,
                    nominal_position,
                    nominal_velocity,
                    nominal_acceleration,
                    current_time);

                const auto capture =
                    ComputeCaptureDistance(
                        old_constraint.velocity_,
                        old_constraint.acceleration_,
                        constraints_[i].max_acceleration_,
                        constraints_[i].max_jerk_);

                const auto predicted_capture =
                    ComputeCaptureDistance(
                        nominal_constraint.velocity_,
                        nominal_constraint.acceleration_,
                        constraints_[i].max_acceleration_,
                        constraints_[i].max_jerk_);

                ConstraintStatus& status = status_[i];

                status.capture_distance_ = capture.distance_;
                status.capture_margin_ =
                    old_constraint.clearance_ - capture.distance_;
                status.predicted_capture_margin_ =
                    nominal_constraint.clearance_ - predicted_capture.distance_;

                status.active_ =
                    additionally_active[i]
                    || status.capture_margin_ <= constraints_[i].activation_tolerance_
                    || status.predicted_capture_margin_ <= constraints_[i].activation_tolerance_;

                const Scalar acceleration_rate = soft_derivatives_ ? Scalar(0) : GetEffectiveAccelerationMarginRate();
                if(!status.active_ && acceleration_rate == Scalar(0)){
                    continue;
                }

                if(soft_derivatives_)
                    soft_solver_.SetTarget(i,old_constraint,constraints_[i].max_acceleration_,constraints_[i].max_jerk_);
                const unsigned row = 5 * i;

                if(!soft_derivatives_ && acceleration_cut[i]){
                    constraint_matrix.row(row + 2) = acceleration_gradient[i].transpose();
                    lower_bound(row + 2) = -constraints_[i].max_acceleration_ - acceleration_offset[i];
                    upper_bound(row + 2) = constraints_[i].max_acceleration_ - acceleration_offset[i];
                }
                if(capture_cut[i]){
                    constraint_matrix.row(row + 4) = capture_gradient[i].transpose();
                    lower_bound(row + 4) = -capture_offset[i];
                }

                // Capture always bounds the normal jerk. In hard mode the
                // derivative intervals are intersected here too; soft mode
                // places them in separate augmented rows with independent slack.
                // The common normal jerk is
                // j_i = gamma_i * u + beta_i. Intersect their scalar intervals
                // before handing them to OSQP. Separate antiparallel rows become
                // numerically troublesome when capture requires exactly -j_bar.
                Scalar jerk_lower = -OSQP_INFTY;
                Scalar jerk_upper = OSQP_INFTY;
                if(status.active_ && !soft_derivatives_){
                    jerk_lower = std::max(-constraints_[i].max_jerk_,
                        (-constraints_[i].max_acceleration_ - old_constraint.acceleration_) / dt_);
                    jerk_upper = std::min(constraints_[i].max_jerk_,
                        (constraints_[i].max_acceleration_ - old_constraint.acceleration_) / dt_);
                }
                if(acceleration_rate > Scalar(0)){
                    // Always evaluated, including well inside the geometric
                    // capture set. Do not relax this barrier when margin_rate
                    // is increased on a capture-constraint retry.
                    jerk_lower = std::max(jerk_lower, -acceleration_rate *
                        (constraints_[i].max_acceleration_ + old_constraint.acceleration_));
                    jerk_upper = std::min(jerk_upper, acceleration_rate *
                        (constraints_[i].max_acceleration_ - old_constraint.acceleration_));
                }
                const Scalar capture_rhs = -old_constraint.velocity_
                    - capture.Dv_ * old_constraint.acceleration_
                    + margin_rate * std::max(Scalar(0), status.capture_margin_);
                if(status.active_ && capture.Da_ > Scalar(0)){
                    // For both braking branches in ComputeCaptureDistance,
                    // -v - Dv*a = -j_bar*Da analytically. Use that identity
                    // instead of dividing two quantities that vanish near rest.
                    jerk_upper = std::min(jerk_upper, -constraints_[i].max_jerk_
                        + margin_rate * std::max(Scalar(0), status.capture_margin_) / capture.Da_);
                } else if(status.active_) {
                    // No control authority in this row; retain a negative RHS
                    // as an infeasible zero row rather than silently dropping it.
                    upper_bound(row) = capture_rhs;
                }

                // Algebraically equal endpoints can differ by a few ulps after
                // capture differentiation. Reconcile only roundoff-sized gaps.
                const Scalar roundoff = Scalar(64) * std::numeric_limits<Scalar>::epsilon()
                    * std::max({Scalar(1), std::abs(jerk_lower), std::abs(jerk_upper)});
                if(std::isfinite(jerk_lower) && std::isfinite(jerk_upper) &&
                   jerk_lower > jerk_upper && jerk_lower - jerk_upper <= roundoff){
                    jerk_lower = jerk_upper = (jerk_lower + jerk_upper) / Scalar(2);
                }
                if(jerk_lower > jerk_upper){
                    // OSQP's bounds-update API rejects l > u. Encode a genuine
                    // empty interval as 0 <= -1 so the solver can report infeasible.
                    upper_bound(row + 1) = Scalar(-1);
                } else {
                    constraint_matrix.row(row + 1) = old_constraint.gamma_.transpose();
                    lower_bound(row + 1) = jerk_lower - old_constraint.beta_;
                    upper_bound(row + 1) = jerk_upper - old_constraint.beta_;
                }

                // At D=max(0,chi)=0, dot(D)=max(0,dot(chi)). Both branches
                // must obey dot(D)<=-v; the excursion branch is the row above.
                if(status.active_ && capture.zero_excursion_transition_)
                    upper_bound(row + 3) = -old_constraint.velocity_
                        + margin_rate * std::max(Scalar(0), status.capture_margin_);

            }

            // Geometry coefficients can have very different magnitudes.
            // ClosestVector sets up OSQP before these coefficients are available,
            // so retain explicit positive row scaling, which preserves the QP.
            for(unsigned row = 0; row < NumSolverConstraints; ++row){
                const Scalar norm = constraint_matrix.row(row).stableNorm();
                if(norm > 0 && std::isfinite(norm)){
                    constraint_matrix.row(row) /= norm;
                    if(lower_bound(row) > -OSQP_INFTY) lower_bound(row) /= norm;
                    if(upper_bound(row) < OSQP_INFTY) upper_bound(row) /= norm;
                }
                // Keep zero rows, including infeasible zero-branch constraints.
            }

            // Opposite faces of a corridor describe the same control direction.
            // Intersect duplicate normalized rows across geometric constraints,
            // too; leaving a tight bound beside its redundant opposite can stall
            // ADMM even after a fresh setup.
            for(unsigned row = 0; row < NumSolverConstraints; ++row){
                if(constraint_matrix.row(row).squaredNorm() == 0) continue;
                for(unsigned other = row + 1; other < NumSolverConstraints; ++other){
                    const Scalar sign = constraint_matrix.row(row).dot(constraint_matrix.row(other)) >= 0 ? Scalar(1) : Scalar(-1);
                    if((constraint_matrix.row(row) - sign*constraint_matrix.row(other)).norm()
                        > Scalar(64)*std::numeric_limits<Scalar>::epsilon()) continue;
                    const Scalar lo = sign > 0 ? lower_bound(other) : -upper_bound(other);
                    const Scalar hi = sign > 0 ? upper_bound(other) : -lower_bound(other);
                    lower_bound(row) = std::max(lower_bound(row), lo);
                    upper_bound(row) = std::min(upper_bound(row), hi);
                    constraint_matrix.row(other).setZero();
                    lower_bound(other) = -OSQP_INFTY;
                    upper_bound(other) = OSQP_INFTY;
                }
                if(lower_bound(row) > upper_bound(row)){
                    constraint_matrix.row(row).setZero();
                    lower_bound(row) = -OSQP_INFTY;
                    upper_bound(row) = Scalar(-1);
                }
            }

            VirtualVector candidate_jerk;
            bool solve_succeeded=false;
            if(soft_derivatives_) {
                candidate_jerk=soft_solver_.Solve(constraint_matrix,lower_bound,upper_bound,
                    input_lower,input_upper,(nominal_acceleration-old_acceleration_)/dt_,dt_);
                solve_succeeded=soft_solver_.LastSolveSucceeded();
            } else {
                solver_.UpdateConstraintMatrix(constraint_matrix);
                solver_.UpdateConstraintBounds(lower_bound, upper_bound);

                // Equivalent unconstrained solution of the acceleration-tracking objective.
                candidate_jerk = solver_.SolveForVector(
                    (nominal_acceleration - old_acceleration_) / dt_);
                recordSolve(pass, margin_rate, false, acceleration_cut, capture_cut);
                if(!solver_.LastSolveSucceeded() &&
                   (solver_.GetSolveStatus() == OSQP_MAX_ITER_REACHED ||
                    solver_.GetSolveStatus() == OSQP_SOLVED_INACCURATE)){
                    // Rebuild scaling from the current matrix and discard stale
                    // dual iterates once. The QP, tolerances and limits are identical.
                    // ClosestVector's copy constructor performs a fresh OSQP setup.
                    auto restarted = solver_;
                    swap(solver_, restarted);
                    candidate_jerk = solver_.SolveForVector(
                        (nominal_acceleration - old_acceleration_) / dt_);
                    recordSolve(pass, margin_rate, true, acceleration_cut, capture_cut);
                }
                solve_succeeded=solver_.LastSolveSucceeded();
            }
            if(!solve_succeeded){
                // A fixed exponential decay rate can make opposite faces
                // incompatible inside the safe set. Allow faster use of the
                // available margin, at most its one-step Euler budget. Actual
                // joint input bounds and endpoint capture remain hard.
                if(margin_rate > 0 && margin_rate < Scalar(1)/dt_){
                    margin_rate = std::min(Scalar(2)*margin_rate, Scalar(1)/dt_);
                    acceleration_cut.fill(false);
                    capture_cut.fill(false);
                    continue;
                }
                update_status_ = UpdateStatus::SolverFailure;
                diagnostic_failure_reason_ = "solver_rejected";
                return false;
            }

            // OSQP may report solved with a small box residual. Correct the
            // optimization input BEFORE integration, then run all nonlinear
            // endpoint checks on that same input. Do not clip acceleration.
            const VirtualVector bounded_jerk = candidate_jerk.cwiseMax(input_lower).cwiseMin(input_upper);
            const Scalar input_correction = (bounded_jerk-candidate_jerk).cwiseAbs().maxCoeff();
            if(input_correction > Scalar(1e-6)/dt_){
                update_status_ = UpdateStatus::SolverFailure;
                diagnostic_failure_reason_ = "joint_input_bound_residual";
                return false;
            }
            candidate_jerk = bounded_jerk;
            if(diagnostics_enabled_ && diagnostic_count_){
                auto& attempt = diagnostic_attempts_[diagnostic_count_-1];
                attempt.input_box_repaired = input_correction > Scalar(0);
                attempt.evaluated_jerk = candidate_jerk;
            }

            // Constant-jerk propagation from governed state k-1 to governed state k.
            const VirtualVector governed_acceleration =
                old_acceleration_ + candidate_jerk * dt_;

            // Reject a numerically unacceptable endpoint; never clip it after
            // solving, which would invalidate the integrated state/capture test.
            if(!governed_acceleration.allFinite() ||
               (governed_acceleration.cwiseAbs().array() >
                virtual_acceleration_limits_.array() + Scalar(1e-8)).any()){
                update_status_ = UpdateStatus::SolverFailure;
                diagnostic_failure_reason_ = "joint_acceleration_limit";
                return false;
            }

            const VirtualVector governed_velocity =
                old_velocity_
                + old_acceleration_ * dt_
                + 0.5 * candidate_jerk * dt_ * dt_;

            const VirtualVector governed_position =
                old_position_
                + old_velocity_ * dt_
                + 0.5 * old_acceleration_ * dt_ * dt_
                + (1.0 / 6.0) * candidate_jerk * dt_ * dt_ * dt_;

            bool retry = false;
            for(unsigned i = 0; i < number_of_constraints_; ++i){
                Constraint governed_constraint;
                constraints_[i].updater_(governed_constraint, governed_position,
                    governed_velocity, governed_acceleration, current_time);
                const auto governed_capture = ComputeCaptureDistance(
                    governed_constraint.velocity_, governed_constraint.acceleration_,
                    constraints_[i].max_acceleration_, constraints_[i].max_jerk_);
                const Scalar governed_margin = governed_constraint.clearance_ - governed_capture.distance_;
                if(diagnostics_enabled_ && diagnostic_count_){
                    auto& attempt = diagnostic_attempts_[diagnostic_count_ - 1];
                    attempt.endpoint_checked[i] = true;
                    attempt.endpoint_acceleration[i] = governed_constraint.acceleration_;
                    attempt.endpoint_margin[i] = governed_margin;
                }
                const bool bad_acceleration = !soft_derivatives_ &&
                    std::abs(governed_constraint.acceleration_) > constraints_[i].max_acceleration_ + Scalar(1e-8);
                if(soft_derivatives_) {
                    Constraint previous_constraint;
                    constraints_[i].updater_(previous_constraint,old_position_,old_velocity_,old_acceleration_,old_time);
                    const Scalar eta=previous_constraint.gamma_.dot(candidate_jerk)+previous_constraint.beta_;
                    auto& slack=derivative_slack_[i];
                    slack.predicted_acceleration=std::max(Scalar(0),std::abs(previous_constraint.acceleration_+dt_*eta)-constraints_[i].max_acceleration_);
                    slack.predicted_jerk=std::max(Scalar(0),std::abs(eta)-constraints_[i].max_jerk_);
                    slack.endpoint_acceleration=std::max(Scalar(0),std::abs(governed_constraint.acceleration_)-constraints_[i].max_acceleration_);
                    slack.endpoint_jerk=std::max(Scalar(0),std::abs(governed_constraint.gamma_.dot(candidate_jerk)+governed_constraint.beta_)-constraints_[i].max_jerk_);
                }
                const bool bad_capture = governed_margin < Scalar(-1e-9);
                // The old-state jerk row predicts acceleration only to first
                // order. Re-linearize the actual integrated endpoint if changing
                // geometry invalidates that prediction. Never commit that state.
                if(bad_acceleration || bad_capture){
                    for(unsigned j = 0; j < VirtualDimension; ++j){
                        const Scalar step = Scalar(1e-3) * std::max(Scalar(1), std::abs(candidate_jerk(j)));
                        VirtualVector dq = VirtualVector::Zero();
                        dq(j) = step;
                        Constraint plus, minus;
                        constraints_[i].updater_(plus,
                            governed_position + dq * (dt_*dt_*dt_/Scalar(6)),
                            governed_velocity + dq * (dt_*dt_/Scalar(2)),
                            governed_acceleration + dq * dt_, current_time);
                        constraints_[i].updater_(minus,
                            governed_position - dq * (dt_*dt_*dt_/Scalar(6)),
                            governed_velocity - dq * (dt_*dt_/Scalar(2)),
                            governed_acceleration - dq * dt_, current_time);
                        if(bad_acceleration)
                            acceleration_gradient[i](j) = (plus.acceleration_ - minus.acceleration_) / (Scalar(2)*step);
                        if(bad_capture){
                            const Scalar gp = plus.clearance_ - ComputeCaptureDistance(plus.velocity_, plus.acceleration_, constraints_[i].max_acceleration_, constraints_[i].max_jerk_).distance_;
                            const Scalar gm = minus.clearance_ - ComputeCaptureDistance(minus.velocity_, minus.acceleration_, constraints_[i].max_acceleration_, constraints_[i].max_jerk_).distance_;
                            capture_gradient[i](j) = (gp-gm)/(Scalar(2)*step);
                        }
                    }
                    if(bad_acceleration){
                        acceleration_offset[i] = governed_constraint.acceleration_
                            - acceleration_gradient[i].dot(candidate_jerk);
                        acceleration_cut[i] = true;
                    }
                    if(bad_capture){
                        capture_offset[i] = governed_margin - capture_gradient[i].dot(candidate_jerk);
                        capture_cut[i] = true;
                    }
                    additionally_active[i] = true;
                    retry = true;
                }
                if(status_[i].active_) continue;
                // Preserve the same early-braking band after projection that
                // is used before projection. Waiting for a negative margin
                // lets a coupled correction consume almost the entire reserve
                // in one step, leaving no room for discrete geometry error.
                if(governed_constraint.clearance_ - governed_capture.distance_ <= constraints_[i].activation_tolerance_
                    || std::abs(governed_constraint.acceleration_) > constraints_[i].max_acceleration_){
                    additionally_active[i] = true;
                    retry = true;
                }
            }
            if(retry) continue;

            model_ptr_->SetState(governed_position, governed_velocity, governed_acceleration);

            jerk_ = candidate_jerk;
            old_position_ = governed_position;
            old_velocity_ = governed_velocity;
            old_acceleration_ = governed_acceleration;
            update_status_ = UpdateStatus::Success;
            return true;
        }
        // Nonlinear corrections may fail to converge within the fixed budget.
        // Retain the previously accepted state rather than commit that candidate.
        update_status_ = UpdateStatus::SolverFailure;
        diagnostic_failure_reason_ = "retry_budget_exhausted";
        return false;
    }

    ConstraintStatus GetConstraintStatus(const size_t& index) const{
        assert(index < number_of_constraints_);
        return status_[index];
    }

    const VirtualVector& GetAcceleration(void) const{
        return old_acceleration_;
    }

    const VirtualVector& GetJerk(void) const{
        return jerk_;
    }

private:
    // All geometry conditions are penalties in this path. Only the joint input
    // box (and the model's existing state bounds) can reject a finite endpoint.
    bool trySoftCapture(Scalar current_time,const VirtualVector& nominal_position,
        const VirtualVector& nominal_velocity,const VirtualVector& nominal_acceleration,
        const VirtualVector& input_lower,const VirtualVector& input_upper) {
        auto fail=[&](const char* reason) {
            update_status_=UpdateStatus::SolverFailure;diagnostic_failure_reason_=reason;return false;
        };
        auto finite=[](const Constraint& c) {
            return std::isfinite(c.clearance_)&&std::isfinite(c.velocity_)&&
                std::isfinite(c.acceleration_)&&std::isfinite(c.beta_)&&c.gamma_.allFinite();
        };
        if(!old_position_.allFinite()||!old_velocity_.allFinite()||!old_acceleration_.allFinite()||
           !nominal_position.allFinite()||!nominal_velocity.allFinite()||!nominal_acceleration.allFinite())
            return fail("soft_capture_nonfinite_state");
        std::array<Constraint,MaxConstraints> previous;
        std::array<gtfo::CaptureDistanceResult<Scalar>,MaxConstraints> captures;
        std::array<bool,MaxConstraints> active{};
        for(unsigned i=0;i<number_of_constraints_;++i) {
            Constraint nominal;
            constraints_[i].updater_(previous[i],old_position_,old_velocity_,old_acceleration_,current_time-dt_);
            constraints_[i].updater_(nominal,nominal_position,nominal_velocity,nominal_acceleration,current_time);
            if(!finite(previous[i])||!finite(nominal))return fail("soft_capture_nonfinite_geometry");
            const auto& data=constraints_[i];
            captures[i]=ComputeCaptureDistance(previous[i].velocity_,previous[i].acceleration_,data.max_acceleration_,data.max_jerk_);
            const auto nc=ComputeCaptureDistance(nominal.velocity_,nominal.acceleration_,data.max_acceleration_,data.max_jerk_);
            if(!std::isfinite(captures[i].distance_)||!std::isfinite(captures[i].Dv_)||
               !std::isfinite(captures[i].Da_)||!std::isfinite(nc.distance_))
                return fail("soft_capture_nonfinite_capture");
            auto& status=status_[i];status.capture_distance_=captures[i].distance_;
            status.capture_margin_=previous[i].clearance_-captures[i].distance_;
            status.predicted_capture_margin_=nominal.clearance_-nc.distance_;
            active[i]=status.capture_margin_<=data.activation_tolerance_||
                status.predicted_capture_margin_<=data.activation_tolerance_;
        }
        // A revised candidate can activate another boundary. Each revision adds
        // an active condition; negative margins never introduce hard cuts.
        for(unsigned pass=0;pass<=number_of_constraints_;++pass) {
            soft_capture_solver_.ClearTargets();
            for(unsigned i=0;i<number_of_constraints_;++i) {
                status_[i].active_=active[i];
                if(active[i])soft_capture_solver_.SetTarget(i,previous[i],constraints_[i].max_acceleration_,
                    constraints_[i].max_jerk_,capture_clearance_scale_[i]);
            }
            const VirtualVector u=soft_capture_solver_.Solve(input_lower,input_upper,
                (nominal_acceleration-old_acceleration_)/dt_,dt_,capture_margin_rate_);
            if(!soft_capture_solver_.LastSolveSucceeded()||!u.allFinite())
                return fail("soft_capture_invalid_penalty_problem");
            const VirtualVector a=old_acceleration_+dt_*u;
            const VirtualVector v=old_velocity_+dt_*old_acceleration_+Scalar(.5)*dt_*dt_*u;
            const VirtualVector q=old_position_+dt_*old_velocity_+
                Scalar(.5)*dt_*dt_*old_acceleration_+(dt_*dt_*dt_/Scalar(6))*u;
            if(!q.allFinite()||!v.allFinite()||!a.allFinite())return fail("soft_capture_nonfinite_endpoint");
            if((u.array()<input_lower.array()-Scalar(1e-8)).any()||
               (u.array()>input_upper.array()+Scalar(1e-8)).any()||
               (a.cwiseAbs().array()>virtual_acceleration_limits_.array()+Scalar(1e-8)).any())
                return fail("soft_capture_joint_input_bound");
            bool added=false;
            for(unsigned i=0;i<number_of_constraints_;++i) {
                Constraint endpoint;constraints_[i].updater_(endpoint,q,v,a,current_time);
                if(!finite(endpoint))return fail("soft_capture_nonfinite_endpoint_geometry");
                const auto& data=constraints_[i];const auto& c=previous[i];
                const auto ec=ComputeCaptureDistance(endpoint.velocity_,endpoint.acceleration_,data.max_acceleration_,data.max_jerk_);
                if(!std::isfinite(ec.distance_))return fail("soft_capture_nonfinite_endpoint_capture");
                const Scalar margin=endpoint.clearance_-ec.distance_;
                const Scalar eta=c.gamma_.dot(u)+c.beta_;
                auto& derivative=derivative_slack_[i];
                derivative.predicted_acceleration=std::max(Scalar(0),std::abs(c.acceleration_+dt_*eta)-data.max_acceleration_);
                derivative.predicted_jerk=std::max(Scalar(0),std::abs(eta)-data.max_jerk_);
                derivative.endpoint_acceleration=std::max(Scalar(0),std::abs(endpoint.acceleration_)-data.max_acceleration_);
                derivative.endpoint_jerk=std::max(Scalar(0),std::abs(endpoint.gamma_.dot(u)+endpoint.beta_)-data.max_jerk_);
                auto& capture=capture_slack_[i];
                capture.margin_rate=std::max(Scalar(0),c.velocity_+
                    captures[i].DirectionalDerivative(c.acceleration_,eta)-capture_margin_rate_*status_[i].capture_margin_);
                const Scalar k=clearance_recovery_rate_;
                capture.clearance_recovery=std::max(Scalar(0),eta-k*k*k*c.clearance_+3*k*k*c.velocity_+3*k*c.acceleration_);
                capture.endpoint_margin=std::max(Scalar(0),-margin);
                if(!active[i]&&(margin<=data.activation_tolerance_||std::abs(endpoint.acceleration_)>data.max_acceleration_)) {
                    active[i]=true;added=true;
                }
            }
            if(added)continue;
            // Keep position/velocity hard bounds effective; do not commit an
            // internally clipped state as if it followed constant joint jerk.
            model_ptr_->SetState(q,v,a);
            if((model_ptr_->GetPosition()-q).norm()>Scalar(1e-9)||
               (model_ptr_->GetVelocity()-v).norm()>Scalar(1e-9)||
               (model_ptr_->GetAcceleration()-a).norm()>Scalar(1e-9))
                return fail("model_state_bound_clipping");
            jerk_=u;old_position_=q;old_velocity_=v;old_acceleration_=a;
            update_status_=UpdateStatus::Success;return true;
        }
        return fail("soft_capture_activation_budget");
    }

    // Fixed capacity, at most two solves per pass: no heap allocation in a solve.
    void recordSolve(unsigned pass, Scalar margin_rate, bool restarted,
        const std::array<bool, MaxConstraints>& acceleration_cut,
        const std::array<bool, MaxConstraints>& capture_cut) {
        if(!diagnostics_enabled_) return;
        assert(diagnostic_count_ < MaxDiagnosticAttempts);
        auto& attempt = diagnostic_attempts_[diagnostic_count_++];
        attempt.pass = pass;
        attempt.margin_rate = margin_rate;
        attempt.restarted = restarted;
        attempt.qp = solver_.GetDiagnostics();
        attempt.input_box_repaired = false;
        attempt.evaluated_jerk = attempt.qp.solution;
        attempt.acceleration_cut = acceleration_cut;
        attempt.capture_cut = capture_cut;
        attempt.endpoint_checked.fill(false);
        for(unsigned i = 0; i < number_of_constraints_; ++i)
            attempt.active[i] = status_[i].active_;
    }
    bool diagnostics_enabled_ = false;
    unsigned diagnostic_count_ = 0;
    const char* diagnostic_failure_reason_ = "none";
    std::array<SolveAttempt, MaxDiagnosticAttempts> diagnostic_attempts_;

    struct ConstraintData{
        TimeVaryingConstraintUpdater updater_;
        Scalar max_acceleration_;
        Scalar max_jerk_;
        Scalar activation_tolerance_;
    };

    Scalar dt_;
    Scalar capture_margin_rate_ = 0;
    Scalar acceleration_margin_rate_ = 0;
    VirtualVector virtual_jerk_limits_ = VirtualVector::Constant(OSQP_INFTY);
    VirtualVector virtual_acceleration_limits_ = VirtualVector::Constant(OSQP_INFTY);
    DynamicsBase<VirtualDimension, Scalar>* model_ptr_;

    VirtualVector old_position_;
    VirtualVector old_velocity_;
    VirtualVector old_acceleration_;
    VirtualVector jerk_;

    std::array<ConstraintData, MaxConstraints> constraints_;
    std::array<ConstraintStatus, MaxConstraints> status_;
    unsigned number_of_constraints_;
    UpdateStatus update_status_ = UpdateStatus::NotRun;

    bool soft_derivatives_=false;
    bool soft_capture_=false;
    Scalar clearance_recovery_rate_=10;
    std::array<Scalar,MaxConstraints> capture_clearance_scale_{};
    std::array<CaptureSlack,MaxConstraints> capture_slack_{};
    SoftCaptureProjection<VirtualDimension,MaxConstraints,Scalar> soft_capture_solver_;
    std::array<DerivativeSlack,MaxConstraints> derivative_slack_{};
    SoftDerivativeProjection<VirtualDimension,MaxConstraints,NumSolverConstraints,Scalar> soft_solver_;
    ClosestVector<VirtualDimension, NumSolverConstraints, Scalar> solver_;
};

}   // namespace constraints
}   // namespace gtfo
