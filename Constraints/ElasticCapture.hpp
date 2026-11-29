#pragma once
#include <Eigen/Dense>
#include <array>
#include <algorithm>
#include <cmath>
#include "../Core/Utils/CaptureDistance.hpp"
#include "CaptureConstraint.hpp"

namespace gtfo { namespace constraints {

// Feasible joint input box with quadratic penalties for Cartesian inequalities.
// This is a single-step elastic QP, not a hard geometric safety certificate.
template<unsigned N, unsigned M>
class ElasticCapture {
public:
    using V=Eigen::Matrix<double,N,1>;
    using H=Eigen::Matrix<double,N,N>;
    using Constraint=CaptureConstraint<N>;
    struct Settings {
        V acceleration=V::Constant(5),jerk=V::Constant(1000);
        double weight=1000, recovery_rate=8, clearance_acceleration=.25, clearance_jerk=2.5;
        V lower=V::Constant(-1e30),upper=V::Constant(1e30);
        double joint_reserve=.002;
    };
    struct Result {V q,v,a,u; double residual=0; unsigned iterations=0;};
    // Configured entry point: no dependency on a CARG instance or robot model.
    template<typename Constraints>
    static bool Step(const V& q,const V& v,const V& a,const V& nominal_a,
        const V& mask,double dt,const Constraints& cs,const Settings& s,Result& out){
        return Step(q,v,a,nominal_a,s.acceleration,s.jerk.cwiseProduct(mask),mask,dt,cs,s,out);
    }
    template<typename Constraints>
    static bool Step(const V& q,const V& v,const V& a,const V& nominal_a,
        const V& acceleration_limit,const V& jerk_limit,const V& mask,double dt,
        const Constraints& cs,const Settings& s,Result& out){
        if(!q.allFinite()||!v.allFinite()||!a.allFinite()||!nominal_a.allFinite()||
           !acceleration_limit.allFinite()||!jerk_limit.allFinite()||!mask.allFinite()||
           !(dt>0)||!std::isfinite(dt)||!(s.weight>0)||!std::isfinite(s.weight)||
           !(s.recovery_rate>0)||!std::isfinite(s.recovery_rate)||
           !(s.clearance_acceleration>0)||!(s.clearance_jerk>0)||
           (acceleration_limit.array()<=0).any()||(jerk_limit.array()<0).any())return false;
        V lo=(-acceleration_limit).cwiseMax(a-dt*jerk_limit);
        V hi=acceleration_limit.cwiseMin(a+dt*jerk_limit);
        for(unsigned j=0;j<N;++j)if(mask[j]==0){
            if(std::abs(v[j])>1e-9||std::abs(a[j])>1e-9)return false;
            lo[j]=hi[j]=0;
        }
        if((lo.array()>hi.array()).any())return false;
        if(!s.lower.allFinite()||!s.upper.allFinite()||(s.lower.array()>s.upper.array()).any()||
           !std::isfinite(s.joint_reserve)||s.joint_reserve<0)return false;
        for(unsigned j=0;j<N;++j)if(mask[j]!=0){
            // Begin joint-limit braking before model saturation. Unlike the
            // Cartesian penalties, mechanical joint limits retain priority.
            const double k=s.recovery_rate;
            const double guard_lo=-k*k*(q[j]-s.lower[j]-s.joint_reserve)-2*k*v[j];
            const double guard_hi=k*k*(s.upper[j]-s.joint_reserve-q[j])-2*k*v[j];
            const double safe_lo=std::max(lo[j],guard_lo),safe_hi=std::min(hi[j],guard_hi);
            if(safe_lo<=safe_hi){lo[j]=safe_lo;hi[j]=safe_hi;}
            else if(guard_hi<lo[j])hi[j]=lo[j];
            else lo[j]=hi[j]; // maximum available braking for an adverse state
            // Exact next-position bounds under the same constant joint jerk.
            lo[j]=std::max(lo[j],6*(s.lower[j]-q[j]-dt*v[j])/(dt*dt)-2*a[j]);
            hi[j]=std::min(hi[j],6*(s.upper[j]-q[j]-dt*v[j])/(dt*dt)-2*a[j]);
            if(lo[j]>hi[j])return false; // no joint-limit-respecting input exists
        }
        std::array<V,6*M> rows;std::array<double,6*M> bounds;unsigned count=0;
        for(unsigned i=0;i<M;++i){const auto& c=cs[i];
            const V gamma=c.gamma_.cwiseProduct(mask);const double norm=gamma.norm();
            if(!std::isfinite(c.clearance_)||!std::isfinite(c.velocity_)||
               !std::isfinite(c.acceleration_)||!std::isfinite(c.beta_)||!gamma.allFinite())return false;
            // A zero-authority Cartesian row adds a constant penalty only.
            if(norm<1e-12)continue;
            auto upper=[&](double sign,double eta){
                rows[count]=sign*gamma/norm;
                bounds[count]=rows[count].dot(a)+dt*(eta-sign*c.beta_)/norm;++count;
            };
            upper(1,s.clearance_jerk);upper(-1,s.clearance_jerk);
            upper(1,(s.clearance_acceleration-c.acceleration_)/dt);
            upper(-1,(s.clearance_acceleration+c.acceleration_)/dt);
            const double k=s.recovery_rate;
            // Stable third-order clearance recovery, including outside states.
            upper(1,k*k*k*c.clearance_-3*k*k*c.velocity_-3*k*c.acceleration_);
            const auto cap=gtfo::ComputeCaptureDistance(c.velocity_,c.acceleration_,s.clearance_acceleration,s.clearance_jerk);
            if(cap.Da_>1e-12&&std::isfinite(cap.distance_)&&std::isfinite(cap.Dv_))
                upper(1,(-c.velocity_-cap.Dv_*c.acceleration_+k*(c.clearance_-cap.distance_))/cap.Da_);
        }
        auto cost=[&](const V& x){double f=.5*(x-nominal_a).squaredNorm();
            for(unsigned i=0;i<count;++i){const double e=std::max(0.,rows[i].dot(x)-bounds[i]);f+=.5*s.weight*e*e;}return f;};
        V x=nominal_a.cwiseMax(lo).cwiseMin(hi);
        // Projected semismooth Newton with an actual-objective line search.
        // Every iterate is box feasible, including the bounded-iteration result.
        for(unsigned it=0;it<48;++it){
            H h=H::Identity();V g=x-nominal_a;
            for(unsigned i=0;i<count;++i){const double e=rows[i].dot(x)-bounds[i];if(e>0){
                g+=s.weight*e*rows[i];h.noalias()+=s.weight*rows[i]*rows[i].transpose();}}
            V rhs=-g;
            for(unsigned j=0;j<N;++j)if(lo[j]==hi[j]||(x[j]<=lo[j]+1e-12&&g[j]>=0)||(x[j]>=hi[j]-1e-12&&g[j]<=0)){
                h.row(j).setZero();h.col(j).setZero();h(j,j)=1;rhs[j]=0;
            }
            V direction=h.ldlt().solve(rhs);
            if(!direction.allFinite())return false;
            if(direction.norm()<1e-10)break;
            const double before=cost(x);bool improved=false;
            for(double step=1;step>1e-9;step*=.5){const V candidate=(x+step*direction).cwiseMax(lo).cwiseMin(hi);
                if(cost(candidate)<=before+1e-4*g.dot(candidate-x)){x=candidate;improved=true;break;}}
            out.iterations=it+1;if(!improved)break;
        }
        out.a=x;out.u=(x-a)/dt;
        out.v=v+dt*a+.5*dt*dt*out.u;
        out.q=q+dt*v+.5*dt*dt*a+(dt*dt*dt/6)*out.u;
        for(unsigned i=0;i<count;++i)out.residual=std::max(out.residual,rows[i].dot(x)-bounds[i]);
        return out.q.allFinite()&&out.v.allFinite()&&out.a.allFinite()&&out.u.allFinite();
    }
};

} } // namespace gtfo::constraints
