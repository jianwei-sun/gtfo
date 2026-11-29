#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

// A deterministic joint-space stopping witness, not a horizon optimizer.
// Joint derivative bounds are analytic; nonlinear path checks are sampled.
// Geometry and joint limits must stay fixed while a saved witness is used.
namespace gtfo { namespace constraints {

template<unsigned N,unsigned M>
class JointBrakingCapture {
public:
    using V=Eigen::Matrix<double,N,1>;
    struct State {V q=V::Zero(),v=V::Zero(),a=V::Zero(),u=V::Zero();};
    struct Settings {
        V acceleration=V::Constant(5),jerk=V::Constant(100);
        V lower=V::Constant(-1e30),upper=V::Constant(1e30);
        double clearance_acceleration=.25,clearance_jerk=2.5;
        double validation_step=.005,max_duration=.8,clearance_reserve=1e-5;
        void Validate()const{
            if(!acceleration.allFinite()||!jerk.allFinite()||!lower.allFinite()||!upper.allFinite()||
               (acceleration.array()<=0).any()||(jerk.array()<=0).any()||
               (acceleration.array()>=1e30).any()||(jerk.array()>=1e30).any()||(lower.array()>upper.array()).any()||
               !std::isfinite(clearance_acceleration)||clearance_acceleration<=0||
               !std::isfinite(clearance_jerk)||clearance_jerk<=0||
               !std::isfinite(validation_step)||validation_step<=0||
               !std::isfinite(max_duration)||max_duration<validation_step||
               !std::isfinite(clearance_reserve)||clearance_reserve<0||
               max_duration/validation_step>1000)
                throw std::invalid_argument("Invalid joint braking-capture settings");
        }
    };
    struct Report {
        bool valid=false;
        const char* reason="not checked";
        unsigned samples=0,attempts=0;
        double duration=0;
        std::array<double,M> capture_distance{},margin{};
    };
    struct Plan {
        State initial;
        V c0=V::Zero(),c1=V::Zero();
        double duration=0;
        Report report;
        State At(double time,bool terminal_left=false)const{
            const double t=std::clamp(time,0.,duration);
            State x;
            x.q=initial.q+t*initial.v+.5*t*t*initial.a+(t*t*t/6)*c0+(t*t*t*t/24)*c1;
            x.v=initial.v+t*initial.a+.5*t*t*c0+(t*t*t/6)*c1;
            x.a=initial.a+t*c0+.5*t*t*c1;
            x.u=c0+t*c1;
            if(time>=duration){x.v.setZero();x.a.setZero();if(!terminal_left)x.u.setZero();}
            return x;
        }
    };
    void Configure(const Settings& settings){settings.Validate();settings_=settings;Reset();}
    void Reset(){ready_=false;elapsed_=0;last_=Report{};}
    bool Ready()const{return ready_;}
    const Report& LastReport()const{return last_;}
    const Report& ActiveReport()const{return active_.report;}
    bool Resting()const{return ready_&&elapsed_>=active_.duration;}

    template<typename Evaluate>
    bool CheckStep(const V& q,const V& v,const V& a,const V& u,double dt,Evaluate&& evaluate){
        Report checked;
        for(double t:{0.,.5*dt,dt}){
            State x;x.q=q+t*v+.5*t*t*a+(t*t*t/6)*u;
            x.v=v+t*a+.5*t*t*u;x.a=a+t*u;x.u=u;
            if(!CheckPoint(x,evaluate,checked,0)){last_=checked;return false;}
        }return true;
    }

    template<typename Evaluate>
    bool TryAccept(const V& q,const V& v,const V& a,const V& movable,Evaluate&& evaluate){
        Plan candidate;
        if(!Build(q,v,a,movable,evaluate,candidate)){last_=candidate.report;return false;}
        active_=candidate;elapsed_=0;ready_=true;last_=candidate.report;return true;
    }
    template<typename Evaluate>
    bool Advance(const V& q,const V& v,const V& a,double dt,Evaluate&& evaluate,State& output){
        if(!ready_||!std::isfinite(dt)||dt<=0){last_.reason="no saved braking witness";return false;}
        const auto expected=active_.At(elapsed_);
        if((q-expected.q).cwiseAbs().maxCoeff()>1e-7||
           (v-expected.v).cwiseAbs().maxCoeff()>1e-7||
           (a-expected.a).cwiseAbs().maxCoeff()>1e-7){last_.reason="braking state mismatch";return false;}
        Report checked;
        for(double offset:{0.,.5*dt,dt})
            if(!CheckPoint(active_.At(elapsed_+offset),evaluate,checked,0)){last_=checked;return false;}
        output=active_.At(elapsed_+dt);
        elapsed_+=dt;return true;
    }

private:
    Settings settings_;
    Plan active_;
    Report last_;
    bool ready_=false;
    double elapsed_=0;

    template<typename Evaluate>
    bool CheckPoint(const State& x,Evaluate& evaluate,Report& report,double reserve)const{
        ++report.samples;
        if(!x.q.allFinite()||!x.v.allFinite()||!x.a.allFinite()||!x.u.allFinite()){
            report.reason="nonfinite braking state";return false;}
        if((x.q.array()<settings_.lower.array()-1e-10).any()||
           (x.q.array()>settings_.upper.array()+1e-10).any()){
            report.reason="braking joint position limit";return false;}
        if((x.a.cwiseAbs().array()>settings_.acceleration.array()+1e-8).any()||
           (x.u.cwiseAbs().array()>settings_.jerk.array()+1e-8).any()){
            report.reason="braking joint derivative limit";return false;}
        const auto cs=evaluate(x.q,x.v,x.a);
        for(unsigned i=0;i<M;++i){const auto& c=cs[i];const double eta=c.gamma_.dot(x.u)+c.beta_;
            if(!std::isfinite(c.clearance_)||!std::isfinite(c.acceleration_)||!std::isfinite(eta)){
                report.reason="nonfinite braking geometry";return false;}
            report.margin[i]=std::min(report.margin[i],c.clearance_-reserve);
            if(c.clearance_<reserve-1e-9){report.reason="insufficient joint braking clearance";return false;}
            if(std::abs(c.acceleration_)>settings_.clearance_acceleration+1e-7||
               std::abs(eta)>settings_.clearance_jerk+1e-6){
                report.reason="braking clearance derivative limit";return false;}
        }
        return true;
    }
    bool JointBounds(const Plan& p)const{
        // Jerk is affine and acceleration is quadratic, so endpoints plus the
        // interior zero-jerk point cover every derivative extremum exactly.
        const auto first=p.At(0),last=p.At(p.duration,true);
        if((first.u.cwiseAbs().array()>settings_.jerk.array()+1e-8).any()||
           (last.u.cwiseAbs().array()>settings_.jerk.array()+1e-8).any())return false;
        for(unsigned j=0;j<N;++j){
            if(std::abs(p.initial.a[j])>settings_.acceleration[j]+1e-8)return false;
            if(p.c1[j]!=0){const double t=-p.c0[j]/p.c1[j];
                if(t>0&&t<p.duration&&std::abs(p.At(t).a[j])>settings_.acceleration[j]+1e-8)return false;}
        }return true;
    }
    template<typename Evaluate>
    bool Build(const V& q,const V& v,const V& a,const V& movable,Evaluate& evaluate,Plan& out)const{
        out.initial.q=q;out.initial.v=v;out.initial.a=a;
        if(!q.allFinite()||!v.allFinite()||!a.allFinite()||!movable.allFinite()||
           ((movable.array()!=0)&&(movable.array()!=1)).any()){
            out.report.reason="invalid braking initial state";return false;}
        for(unsigned j=0;j<N;++j)if(!movable[j]&&(std::abs(v[j])>1e-9||std::abs(a[j])>1e-9)){
            out.report.reason="moving locked braking coordinate";return false;}
        const auto initial_cs=evaluate(q,v,a);
        if(v.isZero(1e-12)&&a.isZero(1e-12)){
            out.initial.v.setZero();out.initial.a.setZero();out.report.margin.fill(std::numeric_limits<double>::infinity());
            out.report.valid=CheckPoint(out.At(0),evaluate,out.report,settings_.clearance_reserve);
            if(out.report.valid)out.report.reason="resting joint braking witness";
            return out.report.valid;
        }
        double base=.02;
        for(unsigned j=0;j<N;++j)if(movable[j]){
            const double u=settings_.jerk[j],aa=std::abs(a[j]);
            // A sufficient duration for both affine-jerk endpoint bounds.
            base=std::max(base,(2*aa+std::sqrt(4*aa*aa+6*u*std::abs(v[j])))/u);
        }
        const std::array<double,6> factors{{1,1.25,1.5,2,3,4}};
        unsigned samples=0,attempts=0;
        for(double factor:factors){
            const double T=std::ceil(base*factor/settings_.validation_step)*settings_.validation_step;
            if(T>settings_.max_duration+1e-12)break;
            ++attempts;Plan p;p.initial=out.initial;p.duration=T;
            p.c0=(-6*v/(T*T)-4*a/T).cwiseProduct(movable);
            p.c1=(12*v/(T*T*T)+6*a/(T*T)).cwiseProduct(movable);
            p.report.duration=T;p.report.margin.fill(std::numeric_limits<double>::infinity());
            if(!JointBounds(p)){out.report.reason="no bounded joint stopping polynomial";continue;}
            const unsigned count=static_cast<unsigned>(std::ceil(T/settings_.validation_step));
            bool valid=true;
            for(unsigned s=0;s<=count&&valid;++s)
                valid=CheckPoint(p.At(T*s/count,s==count),evaluate,p.report,settings_.clearance_reserve);
            if(valid)valid=CheckPoint(p.At(T),evaluate,p.report,settings_.clearance_reserve);
            samples+=p.report.samples;p.report.attempts=attempts;p.report.samples=samples;
            if(valid){
                for(unsigned i=0;i<M;++i)p.report.capture_distance[i]=std::max(0.,initial_cs[i].clearance_-
                    (p.report.margin[i]+settings_.clearance_reserve));
                p.report.valid=true;p.report.reason="joint-limited stopping witness";out=p;return true;
            }
            out.report=p.report;
        }
        out.report.attempts=attempts;out.report.samples=samples;
        if(attempts==0)out.report.reason="joint braking duration exceeds bound";
        return false;
    }
};

} } // namespace gtfo::constraints
