#include "frenet_track.hpp"
#include "mpc_controller.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace mpc;

namespace {

/** Counter-clockwise circle, or an arc of it. */
FrenetTrack circle(double radius, double angle = 2.0 * M_PI, double step = 0.15) {
    std::vector<double> x, y;
    int n = static_cast<int>(angle * radius / step);
    bool closed = angle >= 2.0 * M_PI - 1e-9;
    for (int i = 0; i < n + (closed ? 0 : 1); ++i) {
        double a = angle * i / n;
        x.push_back(radius * std::cos(a));
        y.push_back(radius * std::sin(a));
    }
    FrenetTrack t;
    EXPECT_TRUE(t.build(x, y, closed, 3.0, false));
    return t;
}

} // namespace

TEST(Track, ClosedCircleCurvature) {
    auto t = circle(9.0);
    EXPECT_NEAR(t.getTrackLength(), 2.0 * M_PI * 9.0, 0.02);
    for (double s = -5.0; s < 65.0; s += 0.37) EXPECT_NEAR(std::get<3>(t.getReferencePoint(s)), 1.0 / 9.0, 2e-3) << s;
}

TEST(Track, FrenetRoundTrip) {
    auto t = circle(9.0);
    for (double s = 0.5; s < 56.0; s += 3.1)
        for (double ey : {-1.2, 0.0, 0.9}) {
            auto [x, y, psi] = t.frenetToCartesian(s, ey, 0.1);
            auto [s2, ey2, epsi2, k] = t.cartesianToFrenet(x, y, psi);
            EXPECT_NEAR(s2, s, 1e-3);
            EXPECT_NEAR(ey2, ey, 1e-3);
            EXPECT_NEAR(epsi2, 0.1, 1e-3);
        }
}

TEST(Track, OpenArcCurvatureAtTheEnds) {
    // The wrong sign in the left boundary condition gave 0.55 instead of 0.11 here
    auto t = circle(9.0, M_PI, 0.5);
    EXPECT_FALSE(t.isClosed());
    for (double s = 0.0; s < t.getTrackLength(); s += 0.1) EXPECT_NEAR(std::get<3>(t.getReferencePoint(s)), 1.0 / 9.0, 5e-3) << s;
}

TEST(Track, ClosureDetection) {
    auto arc = [](double angle, int n) {
        std::pair<std::vector<double>, std::vector<double>> p;
        for (int i = 0; i < n; ++i) {
            p.first.push_back(20.0 * std::cos(angle * i / n));
            p.second.push_back(20.0 * std::sin(angle * i / n));
        }
        return p;
    };
    auto [cx, cy] = arc(2.0 * M_PI, 300);
    EXPECT_TRUE(FrenetTrack::isClosedPath(cx, cy));
    auto [ox, oy] = arc(M_PI, 333);  // Front window: many points, still open
    EXPECT_FALSE(FrenetTrack::isClosedPath(ox, oy));
}

TEST(Track, SmallClosedTrackProjection) {
    // Fewer points than the search window used to give a negative index
    auto t = circle(9.0, 2.0 * M_PI, 3.0);
    for (double a = 0.0; a < 6.2; a += 0.3) {
        auto [s, ey, ep, k] = t.cartesianToFrenet(9.0 * std::cos(a), 9.0 * std::sin(a), a + M_PI / 2);
        EXPECT_NEAR(ey, 0.0, 0.05);
    }
}

TEST(Track, WidthIsPerpendicularToTheConeLine) {
    std::vector<double> x, y;
    for (int i = 0; i <= 400; ++i) { x.push_back(i * 0.1); y.push_back(0.0); }
    FrenetTrack t;
    ASSERT_TRUE(t.build(x, y, false, 3.0, false));
    std::vector<Eigen::Vector2d> left, right;
    for (double cx = -1.0; cx <= 41.0; cx += 5.0) {
        left.emplace_back(cx, 1.0);
        right.emplace_back(cx, -(1.5 + 0.02 * cx));
    }
    t.setBoundaryCones(left, right);
    for (double s = 0.0; s <= 39.0; s += 0.7) {
        EXPECT_NEAR(t.getLeftWidth(s), 1.0, 1e-6);  // Between cones too
        EXPECT_NEAR(t.getRightWidth(s), 1.5 + 0.02 * s, 1e-6);
    }
}

TEST(Actuation, TorqueGivesTheRequestedAcceleration) {
    MpcController c;
    const auto& p = c.config();
    for (double v : {5.0, 15.0, 22.0})
        for (double a : {-8.0, -1.5, 0.0, 3.0}) {
            auto t = c.accelToTorques(a, v);
            double force = (t.fl + t.fr + t.rl + t.rr) * p.gear_ratio / p.wheel_radius;
            double accel = (force - 0.5 * p.air_density * p.drag_area * v * v - p.rolling_resistance) / p.vehicle_mass;
            EXPECT_NEAR(accel, a, 1e-9) << v;
        }
}

TEST(Actuation, BrakeBias) {
    MpcController c;
    auto t = c.accelToTorques(-4.0, 10.0);
    EXPECT_LT(t.fl, 0.0);
    EXPECT_DOUBLE_EQ(t.fl, t.fr);
    EXPECT_DOUBLE_EQ(t.rl, t.rr);
    EXPECT_NEAR((t.fl + t.fr) / (t.fl + t.fr + t.rl + t.rr), 0.60, 1e-9);
}

namespace {

/** Drives the controller's own prediction model for `time` seconds, checking every step. */
template <class Check>
VehicleState drive(MpcController& c, VehicleState x, double time, Check&& check) {
    const double dt = c.config().control_dt();
    for (double t = x.t; t < time; t += dt) {
        auto r = c.step(x, t);
        EXPECT_EQ(r.status, StepStatus::OK) << "t = " << t;
        check(r, x);
        x = c.predict(x, t + dt);
    }
    return x;
}

VehicleState onCircle(double radius, double v) {
    VehicleState x;
    x.x = radius; x.psi = M_PI / 2; x.v = v; x.yaw_rate = v / radius;
    return x;
}

} // namespace

TEST(Mpcc, SafeSpeedAllowsBrakingForTheCorner) {
    // 60 m straight, then a corner of 10 m radius
    std::vector<double> x, y;
    for (double s = 0.0; s < 60.0; s += 0.2) { x.push_back(s); y.push_back(0.0); }
    for (double a = 0.0; a < M_PI; a += 0.02) { x.push_back(60.0 + 10.0 * std::sin(a)); y.push_back(10.0 - 10.0 * std::cos(a)); }
    MpcController c;
    ControllerConfig cfg;
    cfg.exploration_grip = 1.0;
    cfg.exploration_speed = cfg.max_straight_speed;
    ASSERT_TRUE(c.init(cfg));
    ASSERT_TRUE(c.track().build(x, y, false, 3.0, false));
    VehicleState st;
    st.x = 1.0; st.v = 5.0;
    c.step(st, 0.0);
    const auto& p = c.config();
    for (double s = 0.0; s < 65.0; s += 1.0) {
        double v0 = c.safeSpeed(s), v1 = c.safeSpeed(s + 1.0);
        EXPECT_LE(v0 * v0, v1 * v1 + 2.0 * p.terminal_decel * 1.0 + 0.2) << s;
    }
    const double v = c.safeSpeed(70.0);  // In the corner: on the lateral grip limit
    EXPECT_NEAR(v * v / 10.0, p.mu_lat * (9.81 + p.loadPerV2() * v * v), 0.8);
    EXPECT_NEAR(c.safeSpeed(c.track().getTrackLength()), 0.0, 1e-6);  // Open track: stop at its end
}

TEST(Mpcc, SettlesOnTheGripLimitInsideTheCorridor) {
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(15.0);
    const auto& p = c.config();
    const double room = 1.5 - p.outline_half_width - p.cone_radius;  // Up to the cones, margin included
    auto end = drive(c, onCircle(15.0, 8.0), 6.0, [&](const StepResult& r, const VehicleState& x) {
        if (x.t < 1.0) return;
        EXPECT_LT(std::abs(r.e_y), room);
        EXPECT_LT(c.gripUse(r.command.accel, x.v * x.yaw_rate, x.v), 1.08);
        EXPECT_LT(c.rearGripUse(r.command.accel, x.v * x.yaw_rate, x.v), 1.08);
    });
    EXPECT_GT(c.gripUse(0.0, end.v * end.yaw_rate, end.v), 0.90);  // And it uses the grip it has
}

TEST(Mpcc, RearAxleLosesGripUnderBraking) {
    MpcController c;
    ControllerConfig cfg;
    cfg.cg_height = 0.0;
    ASSERT_TRUE(c.init(cfg));
    // Without load transfer and longitudinal force both axles of a balanced car are used alike
    const double v = 10.0, a_lat = 9.0, coast = -cfg.dragPerV2() * v * v - cfg.rollingDecel();
    const double flat = c.rearGripUse(-6.0, a_lat, v);
    EXPECT_NEAR(c.rearGripUse(coast, a_lat, 0.1), a_lat / (cfg.mu_rear_lat * 9.81), 0.02);
    // The load that braking moves to the front is missing at the rear
    cfg.cg_height = 0.28;
    MpcController d;
    ASSERT_TRUE(d.init(cfg));
    const double load = cfg.rearWeight() * 9.81 + (1.0 - cfg.aero_front) * cfg.loadPerV2() * v * v;
    EXPECT_NEAR(d.rearGripUse(-6.0, a_lat, v), flat * load / (load - 6.0 * cfg.loadTransfer()), 1e-6);
}

TEST(Mpcc, PredictsTheYawThatTheSteeringDoesNotExplain) {
    // A car that turns 30% more than its steering asks: the rear axle is sliding
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(15.0);
    const auto& p = c.config();
    VehicleState st = onCircle(15.0, 8.0);
    double delta = 0.0;
    for (int i = 0; i < 100; ++i) {
        st.t = i * p.control_dt();
        const auto r = c.step(st, st.t);
        delta = r.command.steering_wheel * p.outer_steering_ratio;
        st.yaw_rate = 1.3 * p.yawRateOf(delta, st.v);
        st.x = 15.0 * std::cos(8.0 * st.t / 15.0);
        st.y = 15.0 * std::sin(8.0 * st.t / 15.0);
        st.psi = 8.0 * st.t / 15.0 + M_PI / 2.0;
    }
    const VehicleState later = c.predict(st, st.t + 0.05);
    EXPECT_NEAR(later.yaw_rate / p.yawRateOf(delta, st.v), 1.3, 0.08);
}

TEST(Mpcc, RecoversFromAnOffsetStart) {
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(40.0);
    auto x = onCircle(40.0, 10.0);
    x.x += 1.2;  // Beyond the allowed corridor: the constraints are soft, the solver must not fail
    double worst = 0.0;
    drive(c, x, 3.0, [&](const StepResult& r, const VehicleState& s) { if (s.t > 1.5) worst = std::max(worst, std::abs(r.e_y)); });
    EXPECT_LT(worst, 0.85);
}

TEST(Safety, StopsBeforeTheEndOfAnOpenTrack) {
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(40.0, M_PI);
    auto x = onCircle(40.0, 12.0);
    double t = 0.0;
    double largest_offset = 0.0;
    for (; t < 60.0 && !(c.isStandstill() && x.v < 0.05); t += c.config().control_dt()) {
        largest_offset = std::max(largest_offset, std::abs(c.step(x, t).e_y));
        x = c.predict(x, t + c.config().control_dt());
    }
    EXPECT_LT(largest_offset, 0.8);  // It brakes along the path, not straight on
    EXPECT_EQ(c.stopReason(), "end of the known track");
    const double s = std::get<0>(c.track().cartesianToFrenet(x.x, x.y, x.psi));
    EXPECT_LT(s, c.track().getTrackLength());
    EXPECT_GT(s, c.track().getTrackLength() - 15.0);
}

TEST(Safety, StaleStateBrakesToStandstill) {
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(30.0);
    VehicleState x;
    x.x = 30.0; x.psi = M_PI / 2; x.v = 12.0;
    double t = 0.0;
    for (; t < 0.2; t += 0.01) {
        x.t = t;
        EXPECT_NE(c.step(x, t).status, StepStatus::SAFE_STOP);
    }
    double braking = 0.0, start = t;  // The state freezes here
    for (; t < start + 6.0 && !c.isStandstill(); t += 0.01) braking = std::min(braking, c.step(x, t).command.accel);
    EXPECT_TRUE(c.isStandstill());
    EXPECT_EQ(c.stopReason(), "vehicle state too old");
    EXPECT_NEAR(braking, -c.config().emergency_decel, 1e-6);
}

TEST(TrackUpdate, KeepsTheTrajectoryWhenTheCenterlineChanges) {
    // The same circle seen as a longer arc with another origin: the command must not jump
    auto arc = [](double from, double to) {
        std::vector<Eigen::Vector2d> c, l, r;
        for (double a = from; a < to; a += 0.02) {
            const Eigen::Vector2d n(std::cos(a), std::sin(a));
            c.push_back(20.0 * n);
            l.push_back(18.3 * n);
            r.push_back(21.7 * n);
        }
        return std::make_tuple(c, l, r);
    };
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    auto [c0, l0, r0] = arc(-0.3, 3.0);
    ASSERT_TRUE(c.updateTrack(c0, false, l0, r0));
    VehicleState x;
    x.x = 20.0;
    x.psi = M_PI / 2.0;
    x.v = 8.0;
    x.yaw_rate = 0.4;
    double t = 0.0, last = 0.0, jump = 0.0;
    auto run = [&](int steps) {
        for (int i = 0; i < steps; ++i, t += c.config().control_dt()) {
            const auto r = c.step(x, t);
            EXPECT_EQ(r.status, StepStatus::OK);
            jump = std::max(jump, std::abs(r.command.steering_wheel - last));
            last = r.command.steering_wheel;
            x = c.predict(x, t + c.config().control_dt());
        }
    };
    run(100);
    jump = 0.0;
    run(20);
    const double usual = jump;
    auto [c1, l1, r1] = arc(-1.1, 4.4);
    ASSERT_TRUE(c.updateTrack(c1, false, l1, r1));
    jump = 0.0;
    run(20);
    EXPECT_LT(jump, usual + 0.01);
}

TEST(Safety, WithoutStateItBrakesAlongTheTrack) {
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(20.0);
    VehicleState x = onCircle(20.0, 10.0), last;
    double t = 0.0, largest = 0.0;
    auto run = [&](double duration, bool lost) {
        for (const double end = t + duration; t < end && !(c.isStandstill() && x.v < 0.05); t += c.config().control_dt()) {
            if (!lost) last = x;
            c.step(last, t);
            x = c.predict(x, t + c.config().control_dt());
            largest = std::max(largest, std::abs(std::hypot(x.x, x.y) - 20.0));
        }
    };
    run(3.0, false);
    run(0.3, true);  // A short interruption: it slows down and goes on
    run(1.0, false);
    EXPECT_FALSE(c.isStopping());
    EXPECT_GT(x.v, 5.0);
    run(6.0, true);
    EXPECT_TRUE(c.isStandstill());
    EXPECT_LT(x.v, 0.05);
    EXPECT_LT(largest, 1.2);  // Held steering would leave the 3 m wide track
}

TEST(Safety, SlowsDownWithoutConesAndGoesOnWhenTheyAreBack) {
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(20.0);
    VehicleState x = onCircle(20.0, 10.0);
    double t = 0.0, largest = 0.0, use = 0.0;
    auto run = [&](double duration, bool cones) {
        for (const double end = t + duration; t < end; t += c.config().control_dt()) {
            if (cones) c.setConesSeen(t);
            const auto r = c.step(x, t);
            if (!cones && x.v > 3.0) use = std::max(use, c.gripUse(r.command.accel, x.v * x.yaw_rate, x.v));
            x = c.predict(x, t + c.config().control_dt());
            largest = std::max(largest, std::abs(std::hypot(x.x, x.y) - 20.0));
        }
    };
    run(3.0, true);
    const double fast = x.v;
    run(0.4, false);  // As long as a few lost scans: nothing happens
    EXPECT_FALSE(c.isWithoutCones());
    EXPECT_GT(x.v, fast - 0.5);
    run(1.1, false);
    EXPECT_TRUE(c.isWithoutCones());
    EXPECT_LT(x.v, fast - 4.0);
    EXPECT_LT(use, 1.15);  // It brakes within the grip that the corner leaves
    run(3.0, true);
    EXPECT_FALSE(c.isWithoutCones());
    EXPECT_GT(x.v, fast - 1.0);
    run(4.0, false);  // Standing still, but ready to go on
    EXPECT_LT(x.v, 0.6);
    EXPECT_FALSE(c.isStopping());
    run(3.0, true);
    EXPECT_GT(x.v, 5.0);
    run(9.5, false);
    EXPECT_TRUE(c.isStopping());
    EXPECT_LT(largest, 1.0);
}

TEST(Safety, StartsAgainWheneverTheConesComeBack) {
    // Neither the previous solution, which stands still, nor the last braking command must keep the
    // car there, even if the corrected pose puts it closer to the cones and turned towards them
    const std::vector<std::pair<double, double>> corrections = {{0.0, 0.12}, {0.3, 0.3}, {0.6, 0.2}};  // Outwards [m], [rad]
    for (const auto& [shift, turn] : corrections)
        for (double without = 1.6; without < 3.2; without += 0.2) {
            MpcController c;
            ASSERT_TRUE(c.init(ControllerConfig{}));
            c.track() = circle(20.0);
            VehicleState x = onCircle(20.0, 10.0);
            bool back = false;
            for (double t = 0.0; t < 6.0 + without; t += c.config().control_dt()) {
                if (t < 2.0 || t > 2.0 + without) c.setConesSeen(t);
                c.step(x, t);
                x = c.predict(x, t + c.config().control_dt());
                if (!back && t > 2.0 + without) {
                    const double r = std::hypot(x.x, x.y);
                    x.x *= 1.0 + shift / r;
                    x.y *= 1.0 + shift / r;
                    x.psi -= turn;
                    back = true;
                }
            }
            EXPECT_GT(x.v, 5.0) << without << " s without cones, moved by " << shift << " m, " << turn << " rad";
        }
}

TEST(Actuators, PlansTheForceAheadOfASlowBrake) {
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(20.0);
    actuators::ActuatorConfig slow;
    slow.brake_delay = 0.15;
    slow.brake_lag = 0.10;
    c.setActuators(slow);
    VehicleState x = onCircle(20.0, 10.0);
    double t = 0.0, worst = 0.0;
    StepResult r;
    for (; t < 4.0; t += c.config().control_dt()) {
        r = c.step(x, t);
        ASSERT_EQ(r.status, StepStatus::OK);
        ASSERT_GT(r.command.plan.force.size() * r.command.plan.dt, slow.brakeLead() + 0.2);
        for (double f : r.command.plan.force) ASSERT_TRUE(std::isfinite(f));
        const double v = x.v;
        x = c.predict(x, t + c.config().control_dt());
        const double given = (x.v - v) / c.config().control_dt();
        if (t > 1.0) worst = std::max(worst, std::abs(given - r.telemetry.a_lon));
    }
    EXPECT_LT(worst, 1.5);
    EXPECT_GT(x.v, 8.0);
}

TEST(Actuators, StopsBeforeTheEndOfTheTrackWithASlowBrake) {
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(40.0, 0.5 * M_PI);
    actuators::ActuatorConfig slow;
    slow.brake_delay = 0.15;
    slow.brake_lag = 0.10;
    c.setActuators(slow);
    auto [px, py, psi] = c.track().frenetToCartesian(2.0, 0.0, 0.0);
    VehicleState x;
    x.x = px; x.y = py; x.psi = psi; x.v = 8.0;
    double t = 0.0;
    StepResult r;
    for (; t < 25.0 && !c.isStandstill(); t += c.config().control_dt()) {
        r = c.step(x, t);
        x = c.predict(x, t + c.config().control_dt());
    }
    EXPECT_TRUE(c.isStandstill());
    EXPECT_LT(r.s, c.track().getTrackLength());
    EXPECT_LT(r.command.plan.at(0.0), 0.0);  // The brakes stay on
    EXPECT_LT(x.v, 0.1);
}

TEST(Actuators, AStopRampsTheWholePlanAtOnce) {
    MpcController c;
    ASSERT_TRUE(c.init(ControllerConfig{}));
    c.track() = circle(20.0);
    c.setActuators({});
    VehicleState x = onCircle(20.0, 10.0);
    double t = 0.0;
    for (; t < 1.0; t += c.config().control_dt()) {
        c.step(x, t);
        x = c.predict(x, t + c.config().control_dt());
    }
    c.requestSafeStop("test");
    const auto r = c.step(x, t);
    // Full deceleration as fast as the jerk limit allows, starting now
    for (double ahead : {0.1, 0.2, 0.3}) {
        const double a = std::max(-c.config().emergency_decel, r.command.accel - c.config().max_jerk * ahead);
        EXPECT_NEAR(r.command.plan.at(ahead), c.accelToForce(a, x.v), 60.0) << ahead;
    }
    EXPECT_LT(r.command.plan.at(0.3), -500.0);
}
