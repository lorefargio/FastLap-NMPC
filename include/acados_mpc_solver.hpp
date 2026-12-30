#ifndef ETDV_MPC_ACADOS_MPC_SOLVER_HPP
#define ETDV_MPC_ACADOS_MPC_SOLVER_HPP

#include "mpcc_layout.hpp"

#include <array>
#include <memory>
#include <vector>

namespace mpc {

using StateVector   = std::array<double, mpcc::X_COUNT>;
using ControlVector = std::array<double, mpcc::U_COUNT>;
using ParamVector   = std::array<double, mpcc::P_COUNT>;

struct MpcSolveResult {
    int status = 0;  // acados status, 0 = success
    int qp_status = 0;
    int qp_iter = 0;
    double solve_time_us = 0.0;
    double time_lin_ms = 0.0;
    double time_qp_ms = 0.0;
    double cost_value = 0.0;
    std::array<double, mpcc::H_COUNT> max_slack{};  // Largest accepted violation of each constraint
    std::vector<StateVector> states;      // Stages 0..N, s relative to the current position
    std::vector<ControlVector> controls;  // Stages 0..N-1
};

/** Cost weights of the MPCC. */
struct MpccWeights {
    double progress = 1.0;  // Reward per metre travelled over the horizon
    double lateral = 0.0, heading = 0.0, accel = 0.0, jerk = 0.0, steering_rate = 0.0;
    // Price of violating a soft constraint: per metre, per unit of grip, per m/s
    double corridor = 0.0, grip = 0.0, speed = 0.0;
};

struct MpccLimits {
    double delta = 0.0, delta_rate = 0.0;
    double accel_min = 0.0, accel_max = 0.0;
    double jerk_min = 0.0, jerk_max = 0.0;
};

/** RAII wrapper around the generated acados solver (one SQP-RTI iteration per call). */
class AcadosMpcSolver {
public:
    AcadosMpcSolver();
    ~AcadosMpcSolver();
    AcadosMpcSolver(const AcadosMpcSolver&) = delete;
    AcadosMpcSolver& operator=(const AcadosMpcSolver&) = delete;

    bool init();
    bool isInitialized() const { return is_initialized_; }

    /** Horizon length and stage time, fixed at code generation. */
    int horizon() const;
    double dt() const;

    void setWeights(const MpccWeights& w);
    void setLimits(const MpccLimits& l);
    void setInitialState(const StateVector& x0);
    void setStageParameters(int stage, const ParamVector& p);

    /** Solution of the last call to solve(), moved by the calls below. */
    const std::vector<StateVector>& guess() const { return states_; }

    /** Forgets the previous solution: straight along the centerline at speed v. */
    void reset(double v);

    /** Moves the previous solution forward by `time` and its origin of s by `ds`. */
    void shift(double time, double ds);

    /** Replaces the states of the first guess, e.g. after a change of the centerline. */
    void setGuess(const std::vector<StateVector>& states);

    MpcSolveResult solve();

private:
    void storeGuess();

    struct Impl;
    std::unique_ptr<Impl> pimpl_;
    std::vector<StateVector> states_;
    std::vector<ControlVector> controls_;
    bool is_initialized_ = false;
};

} // namespace mpc

#endif // ETDV_MPC_ACADOS_MPC_SOLVER_HPP
