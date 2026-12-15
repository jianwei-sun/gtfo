// Included inside CARG: optional native NLopt SLSQP endpoint implementation.
// Decision w = dt * virtual jerk keeps the acceleration-tracking objective
// well scaled. Geometry callbacks and integration are shared with the QP path.
struct NonlinearProblem {
    CARG* owner;
    Scalar time;
    VirtualVector target;
    std::array<Constraint, MaxConstraints> old;
    std::array<bool, MaxConstraints> active{};
    nlopt_opt optimizer = nullptr;
    bool invalid = false;

    void Evaluate(const double* x, double* residual, bool certify = false) {
        const auto& s = *owner;
        VirtualVector w;
        for(unsigned j = 0; j < VirtualDimension; ++j) w(j) = Scalar(x[j]);
        const VirtualVector q = s.old_position_ + s.old_velocity_*s.dt_
            + s.old_acceleration_*(s.dt_*s.dt_/Scalar(2)) + w*(s.dt_*s.dt_/Scalar(6));
        const VirtualVector v = s.old_velocity_ + s.old_acceleration_*s.dt_ + w*(s.dt_/Scalar(2));
        const VirtualVector a = s.old_acceleration_ + w;
        for(unsigned i = 0; i < s.number_of_constraints_; ++i){
            const auto& data = s.constraints_[i];
            Constraint c;
            data.updater_(c, q, v, a, time);
            const Scalar g = c.clearance_ - ComputeCaptureDistance(c.velocity_, c.acceleration_,
                data.max_acceleration_, data.max_jerk_).distance_;
            const Scalar j = old[i].gamma_.dot(w)/s.dt_ + old[i].beta_;
            const Scalar ap = old[i].acceleration_ + s.dt_*j;
            // NLopt uses residual <= 0. The positive scales do not move a boundary.
            const Scalar gs = std::max(Scalar(1e-3), data.activation_tolerance_);
            residual[7*i] = -g/gs;
            residual[7*i+1] = c.acceleration_/data.max_acceleration_ - 1;
            residual[7*i+2] = -c.acceleration_/data.max_acceleration_ - 1;
            residual[7*i+3] = active[i] ? j/data.max_jerk_ - 1 : -1;
            residual[7*i+4] = active[i] ? -j/data.max_jerk_ - 1 : -1;
            residual[7*i+5] = active[i] ? ap/data.max_acceleration_ - 1 : -1;
            residual[7*i+6] = active[i] ? -ap/data.max_acceleration_ - 1 : -1;
            if(!std::isfinite(g) || !std::isfinite(c.acceleration_) || !std::isfinite(j) || !std::isfinite(ap))
                invalid = true;
            if(certify && (g < Scalar(-1e-9)
                || std::abs(c.acceleration_) > data.max_acceleration_ + Scalar(1e-8)
                || (active[i] && (std::abs(j) > data.max_jerk_ + Scalar(1e-7)
                    || std::abs(ap) > data.max_acceleration_ + Scalar(1e-8)))))
                invalid = true;
        }
    }
};

static double NonlinearObjective(unsigned n, const double* x, double* gradient, void* data) noexcept {
    const auto& p = *static_cast<NonlinearProblem*>(data);
    double value = 0;
    for(unsigned j = 0; j < n; ++j){
        const double d = x[j] - p.target(j);
        value += .5*d*d;
        if(gradient) gradient[j] = d;
    }
    return value;
}

static void NonlinearConstraints(unsigned m, double* result, unsigned n,
    const double* x, double* gradient, void* data) noexcept {
    auto& p = *static_cast<NonlinearProblem*>(data);
    try {
        p.Evaluate(x, result);
        if(gradient){
            std::array<double, VirtualDimension> xp{}, xm{};
            std::array<double, 7*MaxConstraints> plus{}, minus{};
            std::copy(x, x+n, xp.begin());
            std::copy(x, x+n, xm.begin());
            // Batch all faces per perturbed state so FK caches remain effective.
            for(unsigned j = 0; j < n; ++j){
                if(p.owner->virtual_jerk_limits_(j) == 0){
                    for(unsigned i = 0; i < m; ++i) gradient[i*n+j] = 0;
                    continue;
                }
                const double h = 1e-5*std::max(1., std::abs(x[j]));
                xp[j] = x[j]+h; xm[j] = x[j]-h;
                p.Evaluate(xp.data(), plus.data());
                p.Evaluate(xm.data(), minus.data());
                for(unsigned i = 0; i < m; ++i) gradient[i*n+j] = (plus[i]-minus[i])/(2*h);
                xp[j] = xm[j] = x[j];
            }
        }
    } catch(...) { p.invalid = true; }
    if(p.invalid){
        std::fill(result, result+m, 1e30);
        if(gradient) std::fill(gradient, gradient+m*n, 0.);
        nlopt_force_stop(p.optimizer);
    }
}

bool TryNonlinearUpdate(Scalar time) {
    nonlinear_status_ = NLOPT_FAILURE;
    update_status_ = UpdateStatus::SolverFailure;
    NonlinearProblem p;
    p.owner = this; p.time = time;
    p.target = model_ptr_->GetAcceleration() - old_acceleration_;
    if(!p.target.allFinite()) return false;
    const VirtualVector nominal_q = model_ptr_->GetPosition();
    const VirtualVector nominal_v = model_ptr_->GetVelocity();
    const VirtualVector nominal_a = model_ptr_->GetAcceleration();
    for(unsigned i = 0; i < number_of_constraints_; ++i){
        auto& data = constraints_[i];
        data.updater_(p.old[i], old_position_, old_velocity_, old_acceleration_, time-dt_);
        Constraint nominal;
        data.updater_(nominal, nominal_q, nominal_v, nominal_a, time);
        const auto capture = ComputeCaptureDistance(p.old[i].velocity_, p.old[i].acceleration_, data.max_acceleration_, data.max_jerk_);
        auto& status = status_[i];
        status.capture_distance_ = capture.distance_;
        status.capture_margin_ = p.old[i].clearance_ - capture.distance_;
        status.predicted_capture_margin_ = nominal.clearance_ - ComputeCaptureDistance(
            nominal.velocity_, nominal.acceleration_, data.max_acceleration_, data.max_jerk_).distance_;
        status.active_ = p.active[i] = status.capture_margin_ <= data.activation_tolerance_
            || status.predicted_capture_margin_ <= data.activation_tolerance_;
        if(!std::isfinite(status.capture_margin_) || !std::isfinite(status.predicted_capture_margin_)
            || !p.old[i].gamma_.allFinite() || !std::isfinite(p.old[i].beta_)) return false;
    }
    std::array<double, VirtualDimension> x{}, lo{}, hi{};
    for(unsigned j = 0; j < VirtualDimension; ++j){
        hi[j] = virtual_jerk_limits_(j) >= OSQP_INFTY ? HUGE_VAL : double(dt_*virtual_jerk_limits_(j));
        lo[j] = -hi[j];
        x[j] = std::clamp(double(jerk_(j)*dt_), lo[j], hi[j]);
    }
    std::unique_ptr<nlopt_opt_s, decltype(&nlopt_destroy)> optimizer(
        nlopt_create(NLOPT_LD_SLSQP, VirtualDimension), &nlopt_destroy);
    if(!optimizer){ nonlinear_status_ = NLOPT_OUT_OF_MEMORY; return false; }
    p.optimizer = optimizer.get();
    std::array<double, 7*MaxConstraints> tolerances{}, residual{};
    tolerances.fill(1e-10);
    if(nlopt_set_lower_bounds(p.optimizer, lo.data()) < 0
        || nlopt_set_upper_bounds(p.optimizer, hi.data()) < 0
        || nlopt_set_min_objective(p.optimizer, NonlinearObjective, &p) < 0
        || (number_of_constraints_ && nlopt_add_inequality_mconstraint(p.optimizer,
            7*number_of_constraints_, NonlinearConstraints, &p, tolerances.data()) < 0)
        || nlopt_set_ftol_abs(p.optimizer, 1e-12) < 0
        || nlopt_set_xtol_rel(p.optimizer, 1e-10) < 0
        || nlopt_set_maxeval(p.optimizer, 300) < 0) return false;
    for(unsigned pass = 0; pass <= number_of_constraints_; ++pass){
        double optimum = 0;
        nonlinear_status_ = nlopt_optimize(p.optimizer, x.data(), &optimum);
        // A roundoff stop can still yield a useful feasible reference. Never
        // trust the solver flag alone: re-evaluate every actual endpoint below.
        if(p.invalid || !((nonlinear_status_ > 0 && nonlinear_status_ < NLOPT_MAXEVAL_REACHED)
            || nonlinear_status_ == NLOPT_ROUNDOFF_LIMITED)) return false;
        VirtualVector w;
        for(unsigned j = 0; j < VirtualDimension; ++j){
            if(!std::isfinite(x[j]) || x[j] < lo[j] || x[j] > hi[j]) return false;
            w(j) = Scalar(x[j]);
        }
        p.Evaluate(x.data(), residual.data(), true);
        if(p.invalid) return false;
        bool retry = false;
        for(unsigned i = 0; i < number_of_constraints_; ++i){
            const Scalar gs = std::max(Scalar(1e-3), constraints_[i].activation_tolerance_);
            if(!p.active[i] && -residual[7*i]*gs <= constraints_[i].activation_tolerance_){
                p.active[i] = status_[i].active_ = true;
                retry = true;
            }
        }
        if(retry) continue;
        const VirtualVector q = old_position_ + old_velocity_*dt_
            + old_acceleration_*(dt_*dt_/Scalar(2)) + w*(dt_*dt_/Scalar(6));
        const VirtualVector v = old_velocity_ + old_acceleration_*dt_ + w*(dt_/Scalar(2));
        const VirtualVector a = old_acceleration_ + w;
        if(!q.allFinite() || !v.allFinite() || !a.allFinite()) return false;
        model_ptr_->SetState(q, v, a);
        old_position_ = q; old_velocity_ = v; old_acceleration_ = a; jerk_ = w/dt_;
        update_status_ = UpdateStatus::Success;
        return true;
    }
    return false;
}
