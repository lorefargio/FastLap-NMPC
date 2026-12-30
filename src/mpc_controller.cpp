#include "mpc_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace mpc {

namespace {
using Clock = std::chrono::steady_clock;
double microseconds(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double, std::micro>(b - a).count();
}
constexpr double kGravity = 9.81;
constexpr double kRearBrake = 0.40;  // Rear share of the total braking force
constexpr int kColdStartIterations = 10;
constexpr double kTableStep = 0.25;  // Resolution of the tables along the track [m]
} // namespace

bool MpcController::init(const ControllerConfig& cfg) {
    cfg_ = cfg;
    if (!solver_.init()) return false;

    MpccWeights w;
    w.progress = cfg_.w_progress;
    w.lateral = cfg_.w_lateral;
    w.heading = cfg_.w_heading;
    w.accel = cfg_.w_accel;
    w.jerk = cfg_.w_jerk;
    w.steering_rate = cfg_.w_steering_rate;
    w.corridor = cfg_.w_corridor;
    w.grip = cfg_.w_grip;
    w.speed = cfg_.w_speed;
    solver_.setWeights(w);

    MpccLimits l;
    l.delta = cfg_.max_steering_angle;
    l.delta_rate = cfg_.max_steering_rate;
    l.accel_min = cfg_.min_accel;
    l.accel_max = cfg_.max_accel;
    l.jerk_min = -cfg_.max_jerk;
    l.jerk_max = cfg_.max_jerk;
    solver_.setLimits(l);
    return true;
}

void MpcController::setActuators(const actuators::ActuatorConfig& cfg) {
    twin_.emplace(Twin{actuators::ActuatorAllocator(cfg), actuators::Response(cfg.brake_delay, cfg.brake_lag),
                       actuators::Response(cfg.motor_delay, 0.0), {}});
}

bool MpcController::updateTrack(const std::vector<Eigen::Vector2d>& centerline, bool closed,
                                const std::vector<Eigen::Vector2d>& left, const std::vector<Eigen::Vector2d>& right) {
    std::vector<double> xs, ys;
    for (const auto& p : centerline) {
        xs.push_back(p.x());
        ys.push_back(p.y());
    }
    FrenetTrack next = track_;  // Copied to keep the count of the revisions
    if (!next.build(xs, ys, closed, cfg_.default_track_width, false)) return false;
    next.setBoundaryCones(left, right);

    if (has_solution_) {
        auto guess = solver_.guess();
        double origin = 0.0, previous = 0.0;
        for (size_t k = 0; k < guess.size(); ++k) {
            auto& g = guess[k];
            auto [x, y, psi] = track_.frenetToCartesian(last_s_ + g[mpcc::X_S], g[mpcc::X_E_Y], g[mpcc::X_E_PSI]);
            auto [s, e_y, e_psi, kappa] = next.cartesianToFrenet(x, y, psi);
            (void)kappa;
            if (k == 0) origin = previous = s;
            double ds = s - previous;
            if (closed) ds = std::remainder(ds, next.getTrackLength());
            const double step = k ? g[mpcc::X_S] - solver_.guess()[k - 1][mpcc::X_S] : 0.0;
            if (std::abs(ds - step) > 2.0 || std::abs(e_y) > cfg_.max_lateral_error) {
                has_solution_ = false;  // A different track: start afresh
                break;
            }
            previous += ds;
            g[mpcc::X_S] = previous - origin;
            g[mpcc::X_E_Y] = e_y;
            g[mpcc::X_E_PSI] = e_psi;
        }
        if (has_solution_) {
            solver_.setGuess(guess);
            last_s_ = origin;
        }
    }
    track_ = std::move(next);
    return true;
}

void MpcController::updateTrackLimits() {
    track_revision_ = track_.revision();
    const double length = track_.getTrackLength();
    const int n = std::max(2, static_cast<int>(length / kTableStep) + 1);
    const double c_down = cfg_.loadPerV2();

    // Two stages are up to max_straight_speed * dt apart: without this erosion a single cone
    // sticking into the track can fall between them.
    const double side = cfg_.outline_half_width + cfg_.cone_radius + cfg_.safety_margin;
    const int sweep = static_cast<int>(std::ceil(0.5 * cfg_.max_straight_speed * solver_.dt() / kTableStep));
    room_left_.assign(n, 1e3);
    room_right_.assign(n, 1e3);
    for (int i = 0; i < n; ++i)
        for (int j = -sweep; j <= sweep; ++j) {
            room_left_[i] = std::min(room_left_[i], track_.getLeftWidth((i + j) * kTableStep) - side);
            room_right_[i] = std::min(room_right_[i], track_.getRightWidth((i + j) * kTableStep) - side);
        }

    safe_speed_.assign(n, speedLimit());
    for (int i = 0; i < n; ++i) {
        // Mean curvature over 3 m: what the car follows, not the ripple of the spline
        double kappa = 0.0;
        for (int j = -3; j <= 3; ++j) kappa += std::get<3>(track_.getReferencePoint(i * kTableStep + 0.5 * j)) / 7.0;
        // v^2 kappa = mu (g + c_down v^2)
        const double net = std::abs(kappa) / (gripScale() * cfg_.mu_lat) - c_down;
        if (net > 1e-6) safe_speed_[i] = std::min(safe_speed_[i], std::sqrt(kGravity / net));
    }
    if (!track_.isClosed()) safe_speed_.back() = 0.0;
    for (int pass = 0; pass < 2; ++pass)  // Twice, so that a circuit also brakes across the start line
        for (int i = n - 1; i >= 0; --i) {
            if (i == n - 1 && !track_.isClosed()) continue;
            const double next = safe_speed_[(i + 1) % n];
            safe_speed_[i] = std::min(safe_speed_[i], std::sqrt(next * next + 2.0 * cfg_.terminal_decel * kTableStep));
        }
}

double MpcController::lookup(const std::vector<double>& table, double s) const {
    const double length = track_.getTrackLength();
    if (track_.isClosed()) {
        s = std::fmod(s, length);
        if (s < 0.0) s += length;
    }
    const double x = std::clamp(s / kTableStep, 0.0, table.size() - 1.0);
    const size_t i = std::min(static_cast<size_t>(x), table.size() - 2);
    return table[i] + (x - i) * (table[i + 1] - table[i]);
}

double MpcController::gripUse(double accel, double a_lat, double v) const {
    const double load = kGravity + cfg_.loadPerV2() * v * v;
    const double a_tyre = accel + cfg_.dragPerV2() * v * v + cfg_.rollingDecel();
    return std::hypot(a_tyre / ((a_tyre > 0.0 ? cfg_.mu_drive : cfg_.mu_brake) * load), a_lat / (cfg_.mu_lat * load));
}

double MpcController::rearGripUse(double accel, double a_lat, double v) const {
    const double load = cfg_.rearWeight() * kGravity + (1.0 - cfg_.aero_front) * cfg_.loadPerV2() * v * v + cfg_.loadTransfer() * accel;
    const double a_tyre = accel + cfg_.dragPerV2() * v * v + cfg_.rollingDecel();
    const double a_x = a_tyre * (a_tyre > 0.0 ? 1.0 : kRearBrake);
    const double a_y = cfg_.rearWeight() * a_lat;
    return std::hypot(a_x / cfg_.mu_rear_lon, a_y / cfg_.mu_rear_lat) / std::max(load, 1.0);
}

ParamVector MpcController::stageParameters(double s0, double s_rel, bool terminal, double v_cap, double yaw_excess) const {
    using namespace mpcc;
    constexpr double h = 1.0;  // Half span of the slopes [m]
    const double s = s0 + s_rel;
    ParamVector p{};
    p[P_S_LIN] = s_rel;

    const double k0 = std::get<3>(track_.getReferencePoint(s - h)), k1 = std::get<3>(track_.getReferencePoint(s + h));
    p[P_KAPPA] = std::get<3>(track_.getReferencePoint(s));
    p[P_DKAPPA] = (k1 - k0) / (2.0 * h);

    // Room for the car axis, seen by the three sections of the car outline
    const std::pair<int, double> sections[] = {{P_WL_F, cfg_.outline_front}, {P_WL_M, 0.0}, {P_WL_R, -cfg_.outline_rear}};
    for (auto [i, offset] : sections) {
        const double at = s + offset;
        p[i] = lookup(room_left_, at);
        p[i + 1] = (lookup(room_left_, at + h) - lookup(room_left_, at - h)) / (2.0 * h);
        p[i + 2] = lookup(room_right_, at);
        p[i + 3] = (lookup(room_right_, at + h) - lookup(room_right_, at - h)) / (2.0 * h);
    }

    p[P_V_MAX] = std::min(speedLimit(), v_cap);
    if (terminal && safeSpeed(s) < v_cap) {
        p[P_V_MAX] = safeSpeed(s);
        p[P_DV_MAX] = (safeSpeed(s + h) - safeSpeed(s - h)) / (2.0 * h);
    }

    p[P_LF] = cfg_.lf;
    p[P_LR] = cfg_.lr;
    p[P_FRONT] = cfg_.outline_front;
    p[P_REAR] = cfg_.outline_rear;
    p[P_C_DRAG] = cfg_.dragPerV2();
    p[P_C_DOWN] = cfg_.loadPerV2();
    p[P_A_ROLL] = cfg_.rollingDecel();
    p[P_K_BETA] = cfg_.slip_per_lat_accel;
    p[P_K_US] = cfg_.understeer_gradient;
    p[P_TAU] = std::max(cfg_.yaw_time_constant, 0.03);  // The integrator step sets the shortest lag
    p[P_YAW_EXCESS] = yaw_excess;
    p[P_MU_LAT] = gripScale() * cfg_.mu_lat;
    p[P_MU_DRIVE] = gripScale() * cfg_.mu_drive;
    p[P_MU_BRAKE] = gripScale() * cfg_.mu_brake;
    p[P_REAR_WEIGHT] = cfg_.rearWeight();
    p[P_REAR_DOWN] = 1.0 - cfg_.aero_front;
    p[P_K_TRANSFER] = cfg_.loadTransfer();
    p[P_REAR_BRAKE] = kRearBrake;
    p[P_MU_REAR_LAT] = gripScale() * cfg_.mu_rear_lat;
    p[P_MU_REAR_LON] = gripScale() * cfg_.mu_rear_lon;
    return p;
}

double MpcController::inForce(double t, double SentCommand::*field) const {
    double value = sent_.empty() ? 0.0 : sent_.front().*field;
    for (const auto& c : sent_) {
        if (c.t > t) break;
        value = c.*field;
    }
    return value;
}

void MpcController::updateYawExcess(const VehicleState& x) {
    if (cfg_.yaw_excess_hold <= 0.0) return;
    const double elapsed = x.t - yaw_model_t_;
    if (yaw_model_t_ < 0.0 || elapsed < 0.0 || elapsed > 0.5) {
        yaw_model_ = x.yaw_rate;
        yaw_excess_ = 0.0;
    } else {
        constexpr double kStep = 0.005;
        for (double t = yaw_model_t_; t < x.t - 1e-6; t += kStep) {
            const double h = std::min(kStep, x.t - t);
            const double target = cfg_.yawRateOf(inForce(t - cfg_.steering_delay, &SentCommand::delta), x.v);
            yaw_model_ += (target - yaw_model_) * (1.0 - std::exp(-h / std::max(cfg_.yaw_time_constant, 1e-3)));
        }
        // Only an excess: the rear axle is sliding. With less yaw than expected it is the front one,
        // and more steering, which is what the prediction would then ask for, does not help it.
        double excess = x.yaw_rate - yaw_model_;
        if (excess * x.yaw_rate < 0.0) excess = 0.0;
        yaw_excess_ += (excess - yaw_excess_) * (1.0 - std::exp(-elapsed / std::max(cfg_.yaw_excess_filter, 1e-3)));
    }
    yaw_model_t_ = x.t;
}

VehicleState MpcController::predict(const VehicleState& state, double t_target) const {
    VehicleState x = state;
    constexpr double kStep = 0.005;
    while (x.t < t_target - 1e-6) {
        const double h = std::min(kStep, t_target - x.t);
        const double delta = inForce(x.t - cfg_.steering_delay, &SentCommand::delta);
        const double accel = !twin_ ? inForce(x.t - cfg_.torque_delay, &SentCommand::accel)
                                    : (twin_->motor.at(x.t) - twin_->brake.at(x.t)) / cfg_.vehicle_mass
                                          - cfg_.dragPerV2() * x.v * x.v - cfg_.rollingDecel();
        const double yaw_target = cfg_.yawRateOf(delta, x.v) + yaw_excess_;
        x.x += h * x.v * std::cos(x.psi + x.beta);
        x.y += h * x.v * std::sin(x.psi + x.beta);
        x.psi += h * x.yaw_rate;
        x.yaw_rate += (yaw_target - x.yaw_rate) * (1.0 - std::exp(-h / std::max(cfg_.yaw_time_constant, 1e-3)));
        x.v = std::max(0.0, x.v + h * accel);
        x.t += h;
    }
    return x;
}

void MpcController::requestSafeStop(const std::string& reason) {
    if (isStopping()) return;
    stop_reason_ = reason.empty() ? "requested" : reason;
    steered_stop_ = true;
    stop_speed_ = std::max(last_speed_, 0.5);
}

ControlCommand MpcController::stopCommand(double now) {
    // The measured speed may be the thing that is missing: integrate the commanded deceleration,
    // with a margin so that the brakes are released only after the car has stopped.
    const double v = stop_speed_;
    ControlCommand cmd = v > 0.0 ? actuate(last_delta_, -cfg_.emergency_decel, v, now) : ControlCommand{};
    if (v > 0.0) planForce(cmd, -cfg_.emergency_decel, v, now, false);
    else if (twin_) cmd.plan.force = {-cfg_.vehicle_mass};  // Holds the car
    cmd.steering_wheel = last_delta_ / cfg_.outer_steering_ratio;
    stop_speed_ = std::max(0.0, v + 0.8 * cmd.accel * cfg_.control_dt());
    return cmd;
}

StepResult MpcController::step(const VehicleState& measured, double now) {
    StepResult out;
    if (!isReady()) return out;

    auto safe_stop = [&](const std::string& reason) {
        requestSafeStop(reason);
        steered_stop_ = false;  // Nothing to steer by, or already at the end of it
        out.status = StepStatus::SAFE_STOP;
        out.command = stopCommand(now);
        return out;
    };
    if (isStopping() && !steered_stop_) return safe_stop(stop_reason_);
    if (!std::isfinite(measured.x + measured.y + measured.psi + measured.v + measured.yaw_rate + measured.beta))
        return safe_stop("non-finite vehicle state");

    // Without a fresh state the car brakes, steering by the pose the model predicts from the
    // commands: held steering would take it off the track. Short interruptions end here.
    const bool blind = now - measured.t > cfg_.state_timeout;
    if (blind) blind_state_ = predict(was_blind_ ? blind_state_ : measured, now);
    was_blind_ = blind;
    const VehicleState& known = blind ? blind_state_ : measured;
    if (twin_) {
        twin_->brake.advance(known.t);
        twin_->motor.advance(known.t);
    }
    if (!blind) updateYawExcess(measured);
    last_speed_ = known.v;
    if (now - measured.t > cfg_.state_lost_timeout) requestSafeStop("vehicle state too old");
    const bool stopping_now = blind || isStopping();

    // 1. Where the car will be when the command computed now takes effect
    auto t_start = Clock::now();
    const VehicleState state = predict(known, now + cfg_.steering_delay);
    const double v = state.v;
    if (isStopping()) {
        stop_speed_ = std::max(v, 0.5);
        if (v <= 0.5) return safe_stop(stop_reason_);
    }
    auto [s, e_y, e_psi, curvature] = track_.cartesianToFrenet(state.x, state.y, state.psi);
    auto t_proj = Clock::now();
    e_psi = FrenetTrack::normalizeAngle(e_psi);
    out.s = s;
    out.e_y = e_y;

    if (std::abs(e_y) > cfg_.max_lateral_error) return safe_stop("lateral error limit exceeded");
    // Stopping distance, counting the time the brakes take to build up
    const double build_up = (cfg_.emergency_decel + std::max(0.0, last_accel_)) / cfg_.max_jerk
                            + (twin_ ? twin_->allocator.config().brakeLead() : 0.0);
    const double stopping = v * build_up + v * v / (2.0 * cfg_.emergency_decel);
    // Brake now, but keep steering, and go on if the next cones appear in the meantime
    const bool at_end = cfg_.stop_at_track_end && !track_.isClosed()
                        && track_.getTrackLength() - s < stopping + (holding_ ? 5.0 : 2.0);
    // Without cones the estimated pose drifts away from them: the allowed speed falls with time. It
    // is a limit for the solver, which brakes within the grip that the corner leaves.
    if (cones_seen_ < 0.0 || now - cones_seen_ <= cfg_.cones_timeout) cones_cap_ = 1e9;
    else cones_cap_ = std::max(0.0, std::min(cones_cap_, v) - cfg_.emergency_decel * cfg_.control_dt());
    const bool hold = at_end || cones_cap_ < 1.0;
    holding_ = at_end;
    if (!hold || v > 0.5) moving_at_ = now;
    if (now - moving_at_ > cfg_.track_end_timeout) return safe_stop(at_end ? "end of the known track" : "no cones");

    if (track_revision_ != track_.revision()) updateTrackLimits();

    // A car at rest is not decelerating, whatever was last commanded. Believing it is, the solver
    // plans to finish braking first, and does so again at every cycle.
    if (v < 0.5 && !hold && !stopping_now) last_accel_ = std::max(last_accel_, 0.0);

    // 2. Initial state and first guess: the previous solution, one control period later.
    //    s is relative to the car, so the solver never sees the lap wrap-around.
    StateVector x0{};
    x0[mpcc::X_E_Y] = e_y;
    x0[mpcc::X_E_PSI] = e_psi;
    x0[mpcc::X_V] = std::max(v, 0.5);
    x0[mpcc::X_DELTA] = last_delta_;
    x0[mpcc::X_R] = state.yaw_rate;
    x0[mpcc::X_A] = last_accel_;
    solver_.setInitialState(x0);

    // After a stop the previous solution stands still, and one iteration per cycle never leaves it
    if (has_solution_ && !hold && !stopping_now && v < 1.0 && solver_.guess().back()[mpcc::X_V] < 1.0) has_solution_ = false;

    auto& td = out.telemetry;
    const int iterations = has_solution_ ? 1 : kColdStartIterations;
    if (has_solution_) {
        const double expected = v * cfg_.control_dt();
        double ds = s - last_s_;
        if (track_.isClosed()) ds = std::remainder(ds, track_.getTrackLength());
        if (std::abs(ds - expected) > 2.0) ds = expected;  // The origin of s moved with a new track
        solver_.shift(cfg_.control_dt(), ds);
        td.error_pred_ey = std::abs(e_y - solver_.guess()[0][mpcc::X_E_Y]);
        td.error_pred_v = std::abs(v - solver_.guess()[0][mpcc::X_V]);
    } else {
        solver_.reset(std::max(v, 3.0));
    }
    last_s_ = s;

    // 3. Solve, with the track expanded around the guess
    const int n = solver_.horizon();
    double horizon_us = 0.0;
    for (int i = 0; i < iterations; ++i) {
        const auto t0 = Clock::now();
        for (int k = 0; k <= n; ++k)
            solver_.setStageParameters(k, stageParameters(s, solver_.guess()[k][mpcc::X_S], k == n,
                                                          std::max(0.5, cones_cap_ - k * solver_.dt() * cfg_.emergency_decel),
                                                          yawExcessAt(k * solver_.dt())));
        horizon_us += microseconds(t0, Clock::now());
        out.solution = solver_.solve();
        if (out.solution.status != 0) break;
    }
    const MpcSolveResult& sol = out.solution;

    // 4. Command: the rates hold until the next cycle, not for the whole stage
    double accel = -2.0;  // Fallback for an isolated failure: steering held, mild braking
    double delta = last_delta_;
    const ControlVector u = sol.controls.front();
    has_solution_ = sol.status == 0 && std::isfinite(u[mpcc::U_JERK]) && std::isfinite(u[mpcc::U_V_DELTA]);
    if (has_solution_) {
        out.status = StepStatus::OK;
        solver_failures_ = 0;
        accel = last_accel_ + u[mpcc::U_JERK] * cfg_.control_dt();
        delta = last_delta_ + u[mpcc::U_V_DELTA] * cfg_.control_dt();
    } else {
        out.status = StepStatus::SOLVER_FAILED;
        if (++solver_failures_ >= cfg_.max_solver_failures) return safe_stop("solver keeps failing");
    }
    if (hold || stopping_now) {
        out.status = isStopping() ? StepStatus::SAFE_STOP : StepStatus::HOLD;
        accel = v > 0.5 ? std::min(accel, -cfg_.emergency_decel) : -1.0;  // Zero would keep it creeping
    }
    const double prev_accel = last_accel_, prev_delta = last_delta_;
    out.command = actuate(delta, accel, v, now);
    planForce(out.command, accel, v, now, has_solution_ && !hold && !stopping_now);

    // 5. Telemetry
    const double track_len = track_.getTrackLength();
    double s_lap = std::fmod(s, track_len);
    if (s_lap < 0.0) s_lap += track_len;
    td.s_lap = s_lap;
    td.progress_pct = s_lap / track_len * 100.0;
    td.x = measured.x;
    td.y = measured.y;
    td.psi = measured.psi;
    td.v = measured.v;
    td.yaw_rate = measured.yaw_rate;
    td.e_y = e_y;
    td.e_psi = e_psi;
    td.kappa_ref = curvature;
    td.w_l = track_.getLeftWidth(s);
    td.w_r = track_.getRightWidth(s);
    td.clearance_left = td.w_l - e_y;
    td.clearance_right = td.w_r + e_y;
    td.min_cone_clearance = std::min(td.clearance_left, td.clearance_right);
    td.v_end_max = safeSpeed(s + sol.states.back()[mpcc::X_S]);
    for (int i = 0; i < mpcc::H_COUNT; ++i) {
        double& slack = i == mpcc::H_GRIP ? td.slack_grip : i == mpcc::H_REAR_GRIP ? td.slack_rear
                        : i == mpcc::H_SPEED ? td.slack_speed : td.slack_corridor;
        slack = std::max(slack, sol.max_slack[i]);
    }
    td.a_lon = out.command.accel;
    td.a_lat = measured.v * measured.yaw_rate;
    td.a_total = std::hypot(td.a_lon, td.a_lat);
    td.friction_util_pct = 100.0 * gripUse(td.a_lon, td.a_lat, measured.v);
    td.friction_headroom = cfg_.mu_lat * (kGravity + cfg_.loadPerV2() * measured.v * measured.v) - td.a_total;
    td.delta_cmd = last_delta_;
    td.steer_wheel_cmd = out.command.steering_wheel;
    td.delta_dot = u[mpcc::U_V_DELTA];
    td.jerk_lon = (last_accel_ - prev_accel) / cfg_.control_dt();
    td.jerk_steer = (last_delta_ - prev_delta) / cfg_.outer_steering_ratio / cfg_.control_dt();
    td.t_fl = out.command.torques.fl;
    td.t_fr = out.command.torques.fr;
    td.t_rl = out.command.torques.rl;
    td.t_rr = out.command.torques.rr;
    td.solver_status = sol.status;
    td.solve_time_us = sol.solve_time_us;
    td.lin_time_ms = sol.time_lin_ms;
    td.qp_time_ms = sol.time_qp_ms;
    td.qp_iter = sol.qp_iter;
    td.cost_value = sol.cost_value;
    td.pred_ey_end = sol.states.back()[mpcc::X_E_Y];
    td.pred_v_end = sol.states.back()[mpcc::X_V];
    td.pred_ey_1 = sol.states[1][mpcc::X_E_Y];
    td.pred_v_1 = sol.states[1][mpcc::X_V];

    out.proj_us = microseconds(t_start, t_proj);
    out.horizon_us = horizon_us;
    return out;
}

ControlCommand MpcController::actuate(double delta, double accel, double v, double now) {
    const double dt = cfg_.control_dt();
    ControlCommand cmd;

    const double accel_step = cfg_.max_jerk * dt;
    cmd.accel = std::clamp(std::clamp(accel, last_accel_ - accel_step, last_accel_ + accel_step),
                           cfg_.min_accel, cfg_.max_accel);
    last_accel_ = cmd.accel;
    cmd.torques = accelToTorques(cmd.accel, v);

    const double max_step = cfg_.max_steering_rate * dt;
    last_delta_ = std::clamp(std::clamp(delta, last_delta_ - max_step, last_delta_ + max_step),
                             -cfg_.max_steering_angle, cfg_.max_steering_angle);
    cmd.steering_wheel = last_delta_ / cfg_.outer_steering_ratio;

    sent_.push_back({now, last_delta_, cmd.accel});
    while (sent_.size() > 2 && sent_[1].t < now - 0.5) sent_.pop_front();
    return cmd;
}

void MpcController::planForce(ControlCommand& cmd, double accel, double v, double now, bool solved) {
    if (!twin_) return;
    constexpr double kStep = 0.02, kSpan = 0.30;
    // The solution starts as soon as the motors can respond: a little early, because the steering is
    // slower. That lead covers what the model misses. Until then holds what was decided before.
    const double start = now + twin_->allocator.config().motor_delay;
    auto& planned = twin_->planned;
    const auto& states = solver_.guess();
    const double a0 = states.front()[mpcc::X_A];
    if (!planned.empty() && planned.back().first >= start) planned.pop_back();
    planned.emplace_back(start, solved ? a0 : cmd.accel);
    while (planned.size() > 2 && planned[1].first <= now) planned.pop_front();

    cmd.plan.dt = kStep;
    cmd.plan.force.clear();
    for (int i = 0; i * kStep <= kSpan + twin_->allocator.config().brakeLead(); ++i) {
        const double t = now + i * kStep;
        double a, speed = v;
        if (!solved) {
            a = std::clamp(accel, cmd.accel - cfg_.max_jerk * i * kStep, cmd.accel + cfg_.max_jerk * i * kStep);
            speed = std::max(0.0, v + cmd.accel * i * kStep);
        } else if (t < start) {
            size_t k = 0;
            while (k + 2 < planned.size() && planned[k + 1].first < t) ++k;
            if (planned.size() < 2) a = planned.front().second;
            else {
                const double w = std::clamp((t - planned[k].first) / (planned[k + 1].first - planned[k].first), 0.0, 1.0);
                a = planned[k].second + w * (planned[k + 1].second - planned[k].second);
            }
        } else {
            const double x = std::min((t - start) / solver_.dt(), states.size() - 1.001);
            const size_t k = static_cast<size_t>(x);
            a = states[k][mpcc::X_A] + (x - k) * (states[k + 1][mpcc::X_A] - states[k][mpcc::X_A]);
            speed = states[k][mpcc::X_V] + (x - k) * (states[k + 1][mpcc::X_V] - states[k][mpcc::X_V]);
        }
        cmd.plan.force.push_back(accelToForce(a, speed));
    }

    twin_->allocator.setPlan(now, cmd.plan, v);
    const actuators::ActuatorCommand c = twin_->allocator.update(now);
    twin_->brake.command(now, c.brake);
    twin_->motor.command(now, 2.0 * c.motor * twin_->allocator.config().torqueToForce());
}

double MpcController::accelToForce(double accel, double v) const {
    return cfg_.vehicle_mass * (accel + cfg_.dragPerV2() * v * v + cfg_.rollingDecel());
}

WheelTorques MpcController::accelToTorques(double accel, double v) const {
    const double torque = accelToForce(accel, v) * cfg_.wheel_radius / cfg_.gear_ratio;  // Sum over the driven or braked wheels
    WheelTorques t;
    if (torque > 0.0) {
        t.rl = t.rr = std::min(0.5 * torque, cfg_.max_torque_per_wheel);
    } else {
        t.fl = t.fr = 0.5 * (1.0 - kRearBrake) * torque;
        t.rl = t.rr = 0.5 * kRearBrake * torque;
    }
    return t;
}

} // namespace mpc
