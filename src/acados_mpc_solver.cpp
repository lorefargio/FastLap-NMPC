#include "acados_mpc_solver.hpp"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <omp.h>

extern "C" {
#include "acados_c/ocp_nlp_interface.h"
#include "acados_solver_mpcc.h"
}

namespace mpc {

static_assert(MPCC_NX == mpcc::X_COUNT && MPCC_NU == mpcc::U_COUNT && MPCC_NP == mpcc::P_COUNT &&
              MPCC_NH == mpcc::H_COUNT, "generated solver and mpcc_layout.hpp do not match");

struct AcadosMpcSolver::Impl {
    mpcc_solver_capsule* capsule = nullptr;
    ocp_nlp_config* config = nullptr;
    ocp_nlp_dims* dims = nullptr;
    ocp_nlp_in* in = nullptr;
    ocp_nlp_out* out = nullptr;
    ocp_nlp_solver* solver = nullptr;

    ~Impl() {
        if (!capsule) return;
        mpcc_acados_free(capsule);
        mpcc_acados_free_capsule(capsule);
    }

    void constraint(int stage, const char* field, const double* value) {
        ocp_nlp_constraints_model_set(config, dims, in, out, stage, field, const_cast<double*>(value));
    }
    void cost(int stage, const char* field, const double* value) {
        ocp_nlp_cost_model_set(config, dims, in, stage, field, const_cast<double*>(value));
    }
};

AcadosMpcSolver::AcadosMpcSolver() : pimpl_(std::make_unique<Impl>()) {}
AcadosMpcSolver::~AcadosMpcSolver() = default;

int AcadosMpcSolver::horizon() const { return MPCC_N; }
double AcadosMpcSolver::dt() const { return pimpl_->in->Ts[0]; }

bool AcadosMpcSolver::init() {
    // acados is built with OpenMP and reads the thread count when the solver is created. On a
    // problem this small, waking the threads costs more than the solve and adds spikes of tens of ms.
    omp_set_num_threads(1);

    auto& a = *pimpl_;
    a.capsule = mpcc_acados_create_capsule();
    if (!a.capsule || mpcc_acados_create(a.capsule) != 0) {
        std::cerr << "[AcadosMpcSolver] could not create the acados solver" << std::endl;
        return false;
    }
    a.config = mpcc_acados_get_nlp_config(a.capsule);
    a.dims   = mpcc_acados_get_nlp_dims(a.capsule);
    a.in     = mpcc_acados_get_nlp_in(a.capsule);
    a.out    = mpcc_acados_get_nlp_out(a.capsule);
    a.solver = mpcc_acados_get_nlp_solver(a.capsule);
    is_initialized_ = true;
    return true;
}

void AcadosMpcSolver::setWeights(const MpccWeights& w) {
    // Progress is linear in s. A least-squares residual against a far point gives the same
    // gradient with a negligible curvature, and keeps the Gauss-Newton Hessian convex.
    constexpr double kFar = 1000.0;
    const double stage[MPCC_NY] = {w.lateral, w.heading, w.accel, w.jerk, w.steering_rate};
    const double terminal[MPCC_NYN] = {w.progress / kFar, w.lateral, w.heading};
    double W[MPCC_NY * MPCC_NY] = {0.0}, W_e[MPCC_NYN * MPCC_NYN] = {0.0}, yref_e[MPCC_NYN] = {kFar};
    for (int i = 0; i < MPCC_NY; ++i) W[i * (MPCC_NY + 1)] = stage[i];
    for (int i = 0; i < MPCC_NYN; ++i) W_e[i * (MPCC_NYN + 1)] = terminal[i];

    double z[MPCC_NH];
    std::fill(z, z + MPCC_NH, w.corridor);
    z[mpcc::H_GRIP] = z[mpcc::H_REAR_GRIP] = w.grip;
    z[mpcc::H_SPEED] = w.speed;

    for (int k = 0; k <= MPCC_N; ++k) {
        pimpl_->cost(k, "W", k < MPCC_N ? W : W_e);
        if (k == 0) continue;  // The initial state is given: no constraint to violate there
        // The terminal cost is not multiplied by the stage time as the others are
        double zk[MPCC_NH];
        for (int i = 0; i < MPCC_NH; ++i) zk[i] = z[i] * (k < MPCC_N ? 1.0 : dt());
        // The terminal speed limit acts on one stage only: full price
        if (k == MPCC_N) zk[mpcc::H_SPEED] = w.speed;
        for (const char* field : {"zl", "zu", "Zl", "Zu"}) pimpl_->cost(k, field, zk);
    }
    pimpl_->cost(MPCC_N, "yref", yref_e);
}

void AcadosMpcSolver::setLimits(const MpccLimits& l) {
    const double lbx[2] = {-l.delta, l.accel_min}, ubx[2] = {l.delta, l.accel_max};
    const double lbu[2] = {l.jerk_min, -l.delta_rate}, ubu[2] = {l.jerk_max, l.delta_rate};
    for (int k = 0; k <= MPCC_N; ++k) {
        if (k > 0) {
            pimpl_->constraint(k, "lbx", lbx);
            pimpl_->constraint(k, "ubx", ubx);
        }
        if (k < MPCC_N) {
            pimpl_->constraint(k, "lbu", lbu);
            pimpl_->constraint(k, "ubu", ubu);
        }
    }
}

void AcadosMpcSolver::setInitialState(const StateVector& x0) {
    pimpl_->constraint(0, "lbx", x0.data());
    pimpl_->constraint(0, "ubx", x0.data());
}

void AcadosMpcSolver::setStageParameters(int stage, const ParamVector& p) {
    mpcc_acados_update_params(pimpl_->capsule, stage, const_cast<double*>(p.data()), MPCC_NP);
}

void AcadosMpcSolver::reset(double v) {
    mpcc_acados_reset(pimpl_->capsule, 1, 0, 0, 0);
    states_.assign(MPCC_N + 1, StateVector{});
    controls_.assign(MPCC_N, ControlVector{});
    for (int k = 0; k <= MPCC_N; ++k) {
        states_[k][mpcc::X_S] = k * dt() * v;
        states_[k][mpcc::X_V] = v;
    }
    storeGuess();
}

void AcadosMpcSolver::shift(double time, double ds) {
    const double f = std::clamp(time / dt(), 0.0, 1.0);
    const double v_end = states_.back()[mpcc::X_V];
    for (int k = 0; k <= MPCC_N; ++k) {
        if (k < MPCC_N) {
            for (int i = 0; i < MPCC_NX; ++i) states_[k][i] += f * (states_[k + 1][i] - states_[k][i]);
        } else {
            states_[k][mpcc::X_S] += f * dt() * v_end;
        }
        if (k < MPCC_N - 1)
            for (int i = 0; i < MPCC_NU; ++i) controls_[k][i] += f * (controls_[k + 1][i] - controls_[k][i]);
    }
    for (auto& x : states_) x[mpcc::X_S] -= ds;
    storeGuess();
}

void AcadosMpcSolver::setGuess(const std::vector<StateVector>& states) {
    states_ = states;
    storeGuess();
}

void AcadosMpcSolver::storeGuess() {
    auto& a = *pimpl_;
    for (int k = 0; k <= MPCC_N; ++k) {
        ocp_nlp_out_set(a.config, a.dims, a.out, a.in, k, "x", states_[k].data());
        if (k < MPCC_N) ocp_nlp_out_set(a.config, a.dims, a.out, a.in, k, "u", controls_[k].data());
    }
}

MpcSolveResult AcadosMpcSolver::solve() {
    MpcSolveResult r;
    auto& a = *pimpl_;
    const auto t0 = std::chrono::steady_clock::now();
    r.status = mpcc_acados_solve(a.capsule);
    r.solve_time_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();

    double time_lin = 0.0, time_qp = 0.0;
    ocp_nlp_get(a.solver, "time_lin", &time_lin);
    ocp_nlp_get(a.solver, "time_qp", &time_qp);
    ocp_nlp_get(a.solver, "qp_iter", &r.qp_iter);
    ocp_nlp_get(a.solver, "qp_status", &r.qp_status);
    ocp_nlp_get(a.solver, "cost_value", &r.cost_value);
    r.time_lin_ms = time_lin * 1000.0;
    r.time_qp_ms = time_qp * 1000.0;

    for (int k = 0; k <= MPCC_N; ++k) {
        ocp_nlp_out_get(a.config, a.dims, a.out, k, "x", states_[k].data());
        if (k < MPCC_N) ocp_nlp_out_get(a.config, a.dims, a.out, k, "u", controls_[k].data());
        if (k == 0) continue;
        double su[MPCC_NH];
        ocp_nlp_out_get(a.config, a.dims, a.out, k, "su", su);
        for (int i = 0; i < MPCC_NH; ++i) r.max_slack[i] = std::max(r.max_slack[i], su[i]);
    }
    r.states = states_;
    r.controls = controls_;
    return r;
}

} // namespace mpc
