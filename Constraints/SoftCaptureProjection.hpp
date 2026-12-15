#pragma once

#include <Eigen/Dense>
#include <Eigen/Cholesky>
#include <array>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "CaptureConstraint.hpp"
#include "../Core/Utils/CaptureDistance.hpp"

namespace gtfo { namespace constraints {

// Joint input box + squared penalties after EXACT elimination of nonnegative
// slacks. No geometric row can make this box problem infeasible. In particular,
// this avoids the poorly scaled augmented-slack OSQP form. y=dt*joint_jerk.
template<unsigned N, unsigned M, typename Scalar = double>
class SoftCaptureProjection {
public:
    using V=Eigen::Matrix<Scalar,N,1>;
    using H=Eigen::Matrix<Scalar,N,N>;
    using C=CaptureConstraint<N,Scalar>;
    enum Status { InvalidInput=-1, Converged=1, BoundedApproximation=2 };

    void SetDerivativeWeights(Scalar acceleration,Scalar jerk) {
        positive(acceleration);positive(jerk);wa_=acceleration;wj_=jerk;
    }
    void SetCaptureWeights(Scalar capture,Scalar recovery,Scalar recovery_rate) {
        positive(capture);positive(recovery);positive(recovery_rate);
        wc_=capture;wr_=recovery;recovery_rate_=recovery_rate;
    }
    void ClearTargets() {active_.fill(false);}
    void SetTarget(unsigned i,const C& c,Scalar acceleration,Scalar jerk,Scalar scale) {
        if(i>=M)throw std::out_of_range("Soft capture target index");
        positive(acceleration);positive(jerk);positive(scale);
        cs_[i]=c;amax_[i]=acceleration;jmax_[i]=jerk;scale_[i]=scale;active_[i]=true;
    }
    int GetSolveStatus() const {return status_;}
    bool LastSolveSucceeded() const {return status_!=InvalidInput;}
    Scalar GetProjectedGradient() const {return projected_gradient_;}
    unsigned GetIterations() const {return iterations_;}

    V Solve(const V& input_lower,const V& input_upper,const V& nominal_jerk,
            Scalar dt,Scalar capture_rate) {
        status_=InvalidInput;iterations_=0;projected_gradient_=std::numeric_limits<Scalar>::infinity();
        if(!(dt>0)||!(capture_rate>0)||!std::isfinite(dt)||!std::isfinite(capture_rate)||
           !input_lower.allFinite()||!input_upper.allFinite()||!nominal_jerk.allFinite()||
           (input_lower.array()>input_upper.array()).any())return V::Zero();
        count_=0;
        for(unsigned i=0;i<M;++i) {
            if(!active_[i])continue;
            const auto& c=cs_[i];
            if(!finite(c))return V::Zero();
            const Scalar A=amax_[i],J=jmax_[i];
            add(std::sqrt(wa_)*c.gamma_/A,std::sqrt(wa_)*(A-c.acceleration_-dt*c.beta_)/A);
            add(-std::sqrt(wa_)*c.gamma_/A,std::sqrt(wa_)*(A+c.acceleration_+dt*c.beta_)/A);
            add(std::sqrt(wj_)*c.gamma_/(dt*J),std::sqrt(wj_)*(J-c.beta_)/J);
            add(-std::sqrt(wj_)*c.gamma_/(dt*J),std::sqrt(wj_)*(J+c.beta_)/J);
            const auto cap=gtfo::ComputeCaptureDistance(c.velocity_,c.acceleration_,A,J);
            if(!std::isfinite(cap.distance_)||!std::isfinite(cap.Dv_)||!std::isfinite(cap.Da_))return V::Zero();
            const Scalar margin=c.clearance_-cap.distance_;
            const Scalar factor=std::sqrt(wc_)/(capture_rate*scale_[i]);
            // dot(g)>=-lambda*g-xi, including SIGNED negative margins.
            // At a positive-part transition both branches share the SAME slack:
            // max(0,excursion violation,zero-branch violation)^2 / 2.
            const Scalar floor=cap.zero_excursion_transition_ ?
                std::max(Scalar(0),factor*(c.velocity_-capture_rate*margin)) : Scalar(0);
            add(factor*cap.Da_*c.gamma_/dt,
                factor*(-c.velocity_-cap.Dv_*c.acceleration_-cap.Da_*c.beta_+capture_rate*margin),floor);
            // Soft clearance recovery also has authority when D_a=0:
            // (d/dt+k)^3 d >= -xi_rec. It is a preference, not a certificate.
            const Scalar k=recovery_rate_;
            add(std::sqrt(wr_)*c.gamma_/(dt*J),std::sqrt(wr_)*
                (k*k*k*c.clearance_-3*k*k*c.velocity_-3*k*c.acceleration_-c.beta_)/J);
        }
        const V lo=dt*input_lower,hi=dt*input_upper,desired=dt*nominal_jerk;
        if(!lo.allFinite()||!hi.allFinite()||!desired.allFinite())return V::Zero();
        for(unsigned i=0;i<count_;++i)
            if(!rows_[i].c.allFinite()||!std::isfinite(rows_[i].b)||!std::isfinite(rows_[i].floor))return V::Zero();
        V x=desired.cwiseMax(lo).cwiseMin(hi);
        for(unsigned it=0;it<80;++it) {
            iterations_=it+1;
            H h;V gradient;derivatives(x,desired,gradient,h);
            if(!gradient.allFinite()||!h.allFinite())return V::Zero();
            V pg=projected(gradient,x,lo,hi);
            if(pg.template lpNorm<Eigen::Infinity>()<=Scalar(1e-7))break;
            for(unsigned j=0;j<N;++j) {
                if(blocked(gradient,x,lo,hi,j)) {
                    h.row(j).setZero();h.col(j).setZero();h(j,j)=1;
                }
            }
            Eigen::LDLT<H> factor(h);
            V direction=factor.solve(-pg);
            const Scalar lipschitz=std::max(Scalar(1),h.trace());
            if(!std::isfinite(lipschitz))return V::Zero();
            if(factor.info()!=Eigen::Success||!direction.allFinite())
                direction=-pg/lipschitz;
            else {
                const V projected_step=(x+direction).cwiseMax(lo).cwiseMin(hi)-x;
                if(gradient.dot(projected_step)>=Scalar(0)||direction.norm()<Scalar(1e-12))
                    direction=-pg/lipschitz;
            }
            const Scalar before=cost(x,desired);
            if(!std::isfinite(before))return V::Zero();
            bool improved=search(x,direction,gradient,desired,lo,hi,before);
            if(!improved)improved=search(x,-pg/lipschitz,gradient,desired,lo,hi,before);
            if(!improved)break;
        }
        H unused;V gradient;derivatives(x,desired,gradient,unused);
        if(!x.allFinite()||!gradient.allFinite()||!std::isfinite(cost(x,desired)))return V::Zero();
        projected_gradient_=projected(gradient,x,lo,hi).template lpNorm<Eigen::Infinity>();
        // An iteration-limited point is still input-box feasible. Geometry is
        // soft, so retain this bounded descent result rather than a fault reset.
        status_=projected_gradient_<=Scalar(1e-7)?Converged:BoundedApproximation;
        return (x/dt).cwiseMax(input_lower).cwiseMin(input_upper);
    }
private:
    struct Row {V c;Scalar b,floor;};
    std::array<Row,6*M> rows_;
    unsigned count_=0,iterations_=0;
    std::array<bool,M> active_{};
    std::array<C,M> cs_;
    std::array<Scalar,M> amax_{},jmax_{},scale_{};
    Scalar wa_=1,wj_=1,wc_=1000,wr_=1,recovery_rate_=10;
    Scalar projected_gradient_=0;
    int status_=InvalidInput;
    static void positive(Scalar x) {
        if(!(x>0)||!std::isfinite(x))throw std::invalid_argument("Soft capture settings must be finite and positive");
    }
    static bool finite(const C& c) {
        return std::isfinite(c.clearance_)&&std::isfinite(c.velocity_)&&
            std::isfinite(c.acceleration_)&&std::isfinite(c.beta_)&&c.gamma_.allFinite();
    }
    void add(const V& c,Scalar b,Scalar floor=0) {
        // A row with no input authority contributes a constant objective only;
        // dropping that constant neither changes the minimizer nor fails it.
        if(c.squaredNorm()==Scalar(0)&&c.allFinite()&&std::isfinite(b)&&std::isfinite(floor))return;
        rows_[count_++]={c,b,floor};
    }
    Scalar cost(const V& x,const V& desired) const {
        Scalar result=Scalar(.5)*(x-desired).squaredNorm();
        for(unsigned i=0;i<count_;++i) {
            const auto& r=rows_[i];const Scalar e=r.c.dot(x)-r.b;
            // Subtract the constant floor cost to improve line-search accuracy.
            if(e>r.floor)result+=Scalar(.5)*(e-r.floor)*(e+r.floor);
        }
        return result;
    }
    void derivatives(const V& x,const V& desired,V& gradient,H& h) const {
        gradient=x-desired;h.setIdentity();
        for(unsigned i=0;i<count_;++i) {
            const auto& r=rows_[i];const Scalar e=r.c.dot(x)-r.b;
            if(e>r.floor) {gradient.noalias()+=e*r.c;h.noalias()+=r.c*r.c.transpose();}
        }
    }
    static bool blocked(const V& g,const V& x,const V& lo,const V& hi,unsigned j) {
        return lo[j]==hi[j]||(x[j]<=lo[j]+Scalar(1e-11)&&g[j]>=0)||
            (x[j]>=hi[j]-Scalar(1e-11)&&g[j]<=0);
    }
    static V projected(const V& g,const V& x,const V& lo,const V& hi) {
        V result=g;for(unsigned j=0;j<N;++j)if(blocked(g,x,lo,hi,j))result[j]=0;return result;
    }
    bool search(V& x,const V& direction,const V& gradient,const V& desired,
                const V& lo,const V& hi,Scalar before) const {
        Scalar step=1;
        for(unsigned it=0;it<32;++it,step*=Scalar(.5)) {
            const V trial=(x+step*direction).cwiseMax(lo).cwiseMin(hi);
            const Scalar trial_cost=cost(trial,desired);
            if(trial.allFinite()&&std::isfinite(trial_cost)&&
               trial_cost<=before+Scalar(1e-4)*gradient.dot(trial-x)+Scalar(1e-14)) {
                if((trial-x).squaredNorm()==0)return false;
                x=trial;return true;
            }
        }
        return false;
    }
};
} } // namespace gtfo::constraints
