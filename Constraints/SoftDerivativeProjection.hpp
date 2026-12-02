#pragma once

#include <array>
#include <cmath>
#include <stdexcept>
#include "CaptureConstraint.hpp"
#include "../Core/Utils/ClosestVector.hpp"

namespace gtfo { namespace constraints {

// Augmented single-step QP. The first N coordinates are dt*joint_jerk;
// the remaining coordinates are sqrt(weight)*physical_slack/target.
// Thus the identity Hessian represents acceleration tracking and independent,
// dimensionless acceleration/jerk violations. Capture rows never receive slack.
template<unsigned N, unsigned M, unsigned H, typename Scalar = double>
class SoftDerivativeProjection {
public:
    static constexpr unsigned Dimension = N + 2*M;
    static constexpr unsigned Rows = H + 4*M;
    using V = Eigen::Matrix<Scalar,N,1>;
    using C = CaptureConstraint<N,Scalar>;
    using Solver = ClosestVector<Dimension,Rows,Scalar>;
    using X = Eigen::Matrix<Scalar,Dimension,1>;
    using A = Eigen::Matrix<Scalar,Rows,Dimension>;
    using B = Eigen::Matrix<Scalar,Rows,1>;

    void SetWeights(Scalar acceleration, Scalar jerk) {
        if(!(acceleration>0) || !(jerk>0) ||
           !std::isfinite(acceleration) || !std::isfinite(jerk))
            throw std::invalid_argument("Soft derivative weights must be finite and positive");
        acceleration_weight_=acceleration; jerk_weight_=jerk;
    }
    bool SetSolverTolerances(Scalar absolute, Scalar relative, c_int iterations) {
        return solver_.SetSolverTolerances(absolute,relative,iterations);
    }
    void ClearTargets() { active_.fill(false); }
    void SetTarget(unsigned i,const C& c,Scalar acceleration,Scalar jerk) {
        targets_[i]=c; acceleration_[i]=acceleration; jerk_[i]=jerk; active_[i]=true;
    }
    c_int GetSolveStatus() const { return solver_.GetSolveStatus(); }
    bool LastSolveSucceeded() const { return succeeded_; }

    V Solve(const Eigen::Matrix<Scalar,H,N>& hard,
            const Eigen::Matrix<Scalar,H,1>& lower,
            const Eigen::Matrix<Scalar,H,1>& upper,
            const V& input_lower,const V& input_upper,
            const V& nominal_jerk,Scalar dt) {
        succeeded_=false;
        A matrix=A::Zero(); B lo=B::Constant(-OSQP_INFTY),hi=B::Constant(OSQP_INFTY);
        matrix.template topLeftCorner<H,N>()=hard/dt;
        lo.template head<H>()=lower; hi.template head<H>()=upper;
        for(unsigned j=0;j<N;++j)
            solver_.SetDimensionBounds(j,dt*input_lower[j],dt*input_upper[j]);
        for(unsigned i=0;i<M;++i) {
            solver_.SetDimensionBounds(N+2*i,0,OSQP_INFTY);
            solver_.SetDimensionBounds(N+2*i+1,0,OSQP_INFTY);
            if(!active_[i]) continue;
            const auto& c=targets_[i]; const unsigned row=H+4*i;
            const Scalar sa=acceleration_[i]/std::sqrt(acceleration_weight_);
            const Scalar sj=jerk_[i]/std::sqrt(jerk_weight_);
            // |alpha + dt*(gamma*u + beta)| <= alpha_bar + xi_a.
            matrix.row(row).template head<N>()=c.gamma_.transpose();
            matrix.row(row+1).template head<N>()=-c.gamma_.transpose();
            matrix(row,N+2*i)=matrix(row+1,N+2*i)=-sa;
            hi[row]=acceleration_[i]-c.acceleration_-dt*c.beta_;
            hi[row+1]=acceleration_[i]+c.acceleration_+dt*c.beta_;
            // |gamma*u + beta| <= eta_bar + xi_j.
            matrix.row(row+2).template head<N>()=c.gamma_.transpose()/dt;
            matrix.row(row+3).template head<N>()=-c.gamma_.transpose()/dt;
            matrix(row+2,N+2*i+1)=matrix(row+3,N+2*i+1)=-sj;
            hi[row+2]=jerk_[i]-c.beta_; hi[row+3]=jerk_[i]+c.beta_;
        }
        if(!matrix.allFinite() || !lo.allFinite() || !hi.allFinite()) return V::Zero();
        // Scale the complete augmented row, including its slack coefficient.
        // This changes conditioning, not the penalty or feasible set.
        for(unsigned r=0;r<Rows;++r) {
            const Scalar norm=matrix.row(r).stableNorm();
            if(norm>0 && std::isfinite(norm)) {
                matrix.row(r)/=norm;
                if(lo[r]>-OSQP_INFTY) lo[r]/=norm;
                if(hi[r]<OSQP_INFTY) hi[r]/=norm;
            }
        }
        solver_.UpdateConstraintMatrix(matrix); solver_.UpdateConstraintBounds(lo,hi);
        X desired=X::Zero(); desired.template head<N>()=dt*nominal_jerk;
        X result=solver_.SolveForVector(desired);
        if(!solver_.LastSolveSucceeded() &&
           (solver_.GetSolveStatus()==OSQP_MAX_ITER_REACHED ||
            solver_.GetSolveStatus()==OSQP_SOLVED_INACCURATE)) {
            auto restarted=solver_; swap(solver_,restarted);
            result=solver_.SolveForVector(desired);
        }
        succeeded_=solver_.LastSolveSucceeded() && result.allFinite();
        if(!succeeded_) return V::Zero();
        return result.template head<N>()/dt;
    }
private:
    Scalar acceleration_weight_=1,jerk_weight_=1;
    std::array<bool,M> active_{};
    std::array<C,M> targets_;
    std::array<Scalar,M> acceleration_{},jerk_{};
    Solver solver_;
    bool succeeded_=false;
};

} } // namespace gtfo::constraints
