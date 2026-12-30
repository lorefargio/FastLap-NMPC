// Closed-loop simulation without a ROS graph: the real MpcController driving PACSim's
// own vehicle model, with PACSim's dead times, start gate and cone hit test.
// Deterministic and faster than real time; PACSim itself remains the referee.
//
//   closed_loop_sim --track FSE23,FSG23 --laps 2
//   closed_loop_sim --track all --grip 0.85 --mass 1.1 --delay 0.02 --noise 1
//   closed_loop_sim --track FSE23 --set mu_lat=0.9 --trace /tmp/out
//   closed_loop_sim --track all --chain shadow       planner judged while the car runs on true data
//   closed_loop_sim --track all --chain perception   the car knows only the cones it has seen
//   closed_loop_sim --track all --actuators 1 --act brake_lag=0.1   rear motors and hydraulic brake
#include "VehicleModel/VehicleModelBicycle.cpp"
#include "VehicleModel/deadTime.hpp"
#include "min_laptime_actuators/actuators.hpp"
#include "cone_track_planner/track_planner.hpp"
#include "mpc_controller.hpp"
#include "perception_model.hpp"
#include "track/trackLoader.hpp"

#include <yaml-cpp/yaml.h>

#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>

namespace {

const std::map<std::string, std::string> kGroups = {
    {"tune", "FSE23,FSG21,FSI24,FSG23,FSCZ24"},
    {"holdout", "FSE22,FSG19,FSO20,FSS22_V1,FSS22_V2"},
    {"all", "FSE23,FSG21,FSI24,FSG23,FSCZ24,FSE22,FSG19,FSO20,FSS22_V1,FSS22_V2"}};

struct Options {
    std::string tracks = "FSE23";
    std::string ws = "/workspace";
    std::string params;
    std::string trace;  // Directory for telemetry; empty = none
    std::vector<std::pair<std::string, double>> overrides;
    int laps = 2;
    int jobs = 6;
    double grip = 1.0, mass = 1.0, delay = 0.0, noise = 0.0;
    double latency = 0.003;  // Pose sampled -> command received [s]
    bool corridor = true;    // false: nominal width everywhere, as before the cone corridor
    double tf_loss = -1.0;   // Time at which the pose freezes [s]; negative = never
    std::string chain = "truth";  // truth | shadow | perception
    sim::PerceptionOptions perception;
    double gap = 0.0, gap_start = 8.0;  // Every 15 s from gap_start the car sees nothing for `gap` seconds,
    double gap_drift = 0.0;             // while its heading estimate drifts by this much [deg/s]
    double range = 30.0;     // Farthest cone given to the planner [m]
    bool actuators = false;  // Force divided between motors and brake, instead of four ideal torques
    std::vector<std::pair<std::string, double>> act_overrides;  // What the car believes of its actuators
    actuators::ActuatorModel::Truth act_truth;                  // How the real ones differ
    actuators::Health health;
    double pads = 1.0;  // Friction of the pads: like brake_gain, but the measured pressure does not show it
    bool aware = true;  // Whether the controller knows its actuators and sends the planned force
    int missing = 0;         // Cones in a row taken away from the track, side and place by --seed
};

std::vector<std::string> split(const std::string& s) {
    std::vector<std::string> out;
    std::stringstream ss(s);
    for (std::string item; std::getline(ss, item, ',');) out.push_back(item);
    return out;
}

mpc::ControllerConfig loadConfig(const Options& opt) {
    mpc::ControllerConfig cfg;
    YAML::Node p = YAML::LoadFile(opt.params)["mpc_controller"]["ros__parameters"];
    std::set<std::string> names;
    cfg.forEach([&](const char* name, double& value) {
        names.insert(name);
        if (p[name]) value = p[name].as<double>();
        for (const auto& [key, v] : opt.overrides)
            if (key == name) value = v;
    });
    for (const auto& kv : opt.overrides)
        if (!names.count(kv.first)) throw std::runtime_error("unknown parameter: " + kv.first);
    return cfg;
}

actuators::ActuatorConfig loadActuators(const Options& opt, const mpc::ControllerConfig& mpc) {
    actuators::ActuatorConfig cfg;
    YAML::Node p = YAML::LoadFile(opt.ws + "/min_laptime_actuators/config/actuators.yaml")["/**"]["ros__parameters"];
    std::set<std::string> names;
    cfg.forEach([&](const char* name, double& value) {
        names.insert(name);
        if (p[name]) value = p[name].as<double>();
        for (const auto& [key, v] : opt.act_overrides)
            if (key == name) value = v;
    });
    for (const auto& kv : opt.act_overrides)
        if (!names.count(kv.first)) throw std::runtime_error("unknown actuator parameter: " + kv.first);
    cfg.wheel_radius = mpc.wheel_radius;
    cfg.gear_ratio = mpc.gear_ratio;
    cfg.max_motor_torque = mpc.max_torque_per_wheel;
    return cfg;
}

/** How the braking force compares with the one asked, and what each axle needs from its tyres. */
struct ActuatorReport {
    std::vector<double> error, share, front_use, rear_use;

    void add(const mpc::ControllerConfig& c, const actuators::WheelForces& f, double wanted, double v, double a_lat) {
        const double total = f.front + f.rear;
        error.push_back(std::abs(total - wanted));
        if (total > -200.0) return;
        share.push_back(f.front / total);
        const double weight = c.vehicle_mass * 9.81, down = c.vehicle_mass * c.loadPerV2() * v * v, L = c.wheelbase();
        const double load_f = weight * c.lr / L + c.aero_front * down - total * c.cg_height / L, load_r = weight + down - load_f;
        const double side = c.vehicle_mass * a_lat;
        front_use.push_back(std::hypot(f.front, side * c.lr / L) / load_f);
        rear_use.push_back(std::hypot(f.rear, side * c.lf / L) / std::max(load_r, 1.0));
    }
    std::string text() {
        auto q = [](std::vector<double>& x, double p) {
            if (x.empty()) return 0.0;
            std::sort(x.begin(), x.end());
            return x[static_cast<size_t>(p * (x.size() - 1))];
        };
        char buf[240];
        std::snprintf(buf, sizeof buf, "  actuators: force error p50=%.0f p95=%.0f N  front share min=%.3f p50=%.3f max=%.3f  tyre use p99 front=%.2f rear=%.2f",
                      q(error, 0.5), q(error, 0.95), q(share, 0.0), q(share, 0.5), q(share, 1.0), q(front_use, 0.99), q(rear_use, 0.99));
        return buf;
    }
};

// PACSim's car outline for cone hits, from the CG (competitionLogic.cpp, evaluateConeHit)
constexpr double kFront = 1.65, kRear = 1.05, kHalfWidth = 0.6, kConeHalf = 0.114;

// Distance between the car outline and the cone centre, minus the cone half width
double coneClearance(const Eigen::Vector2d& cone, const Eigen::Vector3d& pos, double yaw) {
    Eigen::Vector2d d = Eigen::Rotation2Dd(-yaw) * (cone - pos.head<2>());
    double dx = std::max({d.x() - kFront, -kRear - d.x(), 0.0});
    double dy = std::max(std::abs(d.y()) - kHalfWidth, 0.0);
    return std::hypot(dx, dy) - kConeHalf;
}

bool coneHit(const Eigen::Vector2d& cone, const Eigen::Vector3d& pos, double yaw) {
    auto in_car = [&](const Eigen::Vector2d& p) {
        Eigen::Vector2d d = Eigen::Rotation2Dd(-yaw) * (p - pos.head<2>());
        return d.x() < kFront && d.x() > -kRear && std::abs(d.y()) < kHalfWidth;
    };
    for (double sx : {-1.0, 1.0})
        for (double sy : {-1.0, 1.0}) {
            if (in_car(cone + kConeHalf * Eigen::Vector2d(sx, sy))) return true;
            Eigen::Vector2d corner = pos.head<2>()
                + Eigen::Rotation2Dd(yaw) * Eigen::Vector2d(sx > 0 ? kFront : -kRear, sy * kHalfWidth);
            if ((corner - cone).cwiseAbs().maxCoeff() < kConeHalf) return true;
        }
    return false;
}

/** Judges the planner against the true track. */
struct PlannerReport {
    int updates = 0, wrong_side = 0, wrong_near = 0, strays = 0;
    double closed_at = -1.0, max_offset = 0.0, max_ms = 0.0, closed_offset = 0.0, closed_p90 = 0.0;
    double min_ahead = 1e9;
    std::vector<double> ahead;

    void judge(const planner::TrackEstimate& est, const Track& lms, const mpc::FrenetTrack& truth, double s_car,
               const Eigen::Vector2d& car, double travelled, double ms) {
        ++updates;
        max_ms = std::max(max_ms, ms);
        mpc::FrenetTrack ref = truth;  // The projection remembers its last result
        std::vector<double> offsets{0.0};
        for (const auto& p : est.centerline) offsets.push_back(std::abs(std::get<1>(ref.cartesianToFrenet(p.x(), p.y(), 0.0))));
        std::sort(offsets.begin(), offsets.end());
        const double offset = offsets.back();
        max_offset = std::max(max_offset, offset);
        auto distance = [](const std::vector<Landmark>& lane, const Eigen::Vector2d& p) {
            double d = 1e9;
            for (const auto& lm : lane) d = std::min(d, (lm.position.head<2>() - p).norm());
            return d;
        };
        int wrong = 0, near = 0, stray = 0;
        for (const auto* side : {&est.left, &est.right})
            for (const auto& p : *side) {
                const double own = distance(side == &est.left ? lms.left_lane : lms.right_lane, p);
                const double other = distance(side == &est.left ? lms.right_lane : lms.left_lane, p);
                wrong += other < own && other < 0.5;
                near += other < own && other < 0.5 && (p - car).norm() < 15.0;
                stray += std::min(own, other) > 0.5;
            }
        wrong_side = std::max(wrong_side, wrong);
        wrong_near = std::max(wrong_near, near);
        strays = std::max(strays, stray);
        if (est.closed) {
            closed_offset = offset;
            closed_p90 = offsets[offsets.size() * 9 / 10];
            if (closed_at < 0.0) closed_at = travelled;
        } else if (!est.centerline.empty()) {
            const auto end = est.centerline.back();
            const double s_end = std::get<0>(ref.cartesianToFrenet(end.x(), end.y(), 0.0));
            const double a = std::remainder(s_end - s_car, truth.getTrackLength());
            ahead.push_back(a);
            min_ahead = std::min(min_ahead, a);
        }
    }
    std::string text(size_t true_cones, const planner::TrackEstimate& est) {
        std::sort(ahead.begin(), ahead.end());
        char buf[320];
        std::snprintf(buf, sizeof buf,
                      "  planner: closed@%.0fm cones %zu/%zu wrong=%d (near %d) stray=%d offset max=%.2f lap max=%.2f p90=%.2f  ahead p5=%.1f p50=%.1f m  %.1f ms",
                      closed_at, est.left.size() + est.right.size(), true_cones, wrong_side, wrong_near, strays, max_offset, closed_offset, closed_p90,
                      ahead.empty() ? 0.0 : ahead[ahead.size() / 20], ahead.empty() ? 0.0 : ahead[ahead.size() / 2], max_ms);
        return buf;
    }
};

int runTrack(const std::string& name, const Options& opt) {
    Eigen::Vector3d start_pos, start_or;
    Track lms = loadMap(opt.ws + "/pacsim/tracks/" + name + "_dense_centerline.yaml", start_pos, start_or);
    lms = transformTrack(lms, start_pos, start_or);
    // transformTrack does not move centerline_smooth: only valid with the start pose at the origin
    if (!start_pos.isZero(1e-6) || !start_or.isZero(1e-6)) throw std::runtime_error("start pose is not the origin");

    std::vector<Eigen::Vector2d> gone;
    if (opt.missing > 0) {
        std::mt19937 pick(opt.perception.seed);
        auto& lane = pick() % 2 ? lms.left_lane : lms.right_lane;
        const size_t first = 6 + pick() % (lane.size() - 12 - opt.missing);  // Not at the start line
        for (int k = 0; k < opt.missing; ++k) gone.push_back(lane[first + k].position.head<2>());
        lane.erase(lane.begin() + first, lane.begin() + first + opt.missing);
    }

    YAML::Node vehicle = YAML::LoadFile(opt.ws + "/pacsim/config/vehicleModel.yaml")["vehicle_model"];
    YAML::Node bike = vehicle["simple_bicycle_model"];
    bike["m"] = bike["m"].as<double>() * opt.mass;
    bike["Izz"] = bike["Izz"].as<double>() * opt.mass;
    ConfigElement vehicle_cfg(vehicle);
    VehicleModelBicycle car;
    car.readConfig(vehicle_cfg);
    const Wheels grip{opt.grip, opt.grip, opt.grip, opt.grip, 0.0};

    // The generated solver prints on creation: keep stdout for the results
    mpc::MpcController ctrl;
    std::cout.setstate(std::ios::failbit);
    bool ok = ctrl.init(loadConfig(opt));
    std::vector<double> xs, ys;
    for (const auto& p : lms.centerline_smoothed) {
        xs.push_back(p.position.x());
        ys.push_back(p.position.y());
    }
    ok = ok && ctrl.track().build(xs, ys, mpc::FrenetTrack::isClosedPath(xs, ys), ctrl.config().default_track_width, false);
    const bool known = opt.chain != "perception";  // Whether the car is given the true track
    if (ok && opt.corridor) {
        std::vector<Eigen::Vector2d> left, right;
        for (const auto& lm : lms.left_lane) left.push_back(lm.position.head<2>());
        for (const auto& lm : lms.right_lane) right.push_back(lm.position.head<2>());
        ctrl.track().setBoundaryCones(left, right);
    }
    const mpc::FrenetTrack truth_track = ctrl.track();
    if (!known) ctrl.track() = mpc::FrenetTrack();
    std::cout.clear();
    if (!ok) {
        std::printf("%-9s INIT_FAILED\n", name.c_str());
        return 1;
    }

    mpc::utils::MPCLogger logger;
    std::ofstream truth, planner_log;
    if (!opt.trace.empty()) {
        logger.init(opt.trace + "/" + name);
        truth.open(opt.trace + "/" + name + "/truth.csv");
        planner_log.open(opt.trace + "/" + name + "/planner.csv");
        planner_log << "time,revision,closed,kind,x,y,info\n";
        truth << "time,vx,vy,ax,ay,yaw_rate,delta,a_cmd,s,clearance\n";
    }

    struct Cone { Eigen::Vector2d p; bool hit = false; };
    std::vector<Cone> cones;
    for (const auto* lane : {&lms.left_lane, &lms.right_lane, &lms.unknown})
        for (const auto& lm : *lane) cones.push_back({lm.position.head<2>()});
    const Eigen::Vector2d gate_a = lms.time_keeping_gates.at(0).first.position.head<2>();
    const Eigen::Vector2d gate_b = lms.time_keeping_gates.at(0).second.position.head<2>();

    // Perception and planner
    sim::PerceptionModel perception(opt.ws + "/pacsim/config/perception.yaml", opt.perception);
    planner::ConeMapConfig map_cfg;
    map_cfg.max_range = opt.range;
    planner::ConeMap cone_map(map_cfg);
    planner::TrackPlanner planner;
    PlannerReport planner_report;
    std::vector<sim::TrueCone> true_cones;
    for (const auto& lm : lms.left_lane) true_cones.push_back({lm.position.head<2>(), 1});
    for (const auto& lm : lms.right_lane) true_cones.push_back({lm.position.head<2>(), -1});
    for (const auto& lm : lms.unknown) true_cones.push_back({lm.position.head<2>(), 0});
    std::deque<std::pair<double, planner::Pose>> poses;  // To place late scans where they were taken
    double travelled = 0.0, max_swap_ms = 0.0, hold_time = 0.0;

    DeadTime<double> steer_delay(0.05 + opt.delay);
    DeadTime<Wheels> torque_delay(0.02 + opt.delay);
    const actuators::ActuatorConfig act_cfg = loadActuators(opt, ctrl.config());
    if (opt.actuators && opt.aware) ctrl.setActuators(act_cfg);
    actuators::ActuatorAllocator allocator(act_cfg);
    actuators::ActuatorModel::Truth act_truth = opt.act_truth;
    act_truth.brake_gain *= opt.pads;
    actuators::ActuatorModel plant(act_cfg, act_truth, 0.02);
    ActuatorReport act_report;
    double wanted = 0.0;  // Force [N]
    std::mt19937 rng(opt.perception.seed);
    std::normal_distribution<double> gauss(0.0, 1.0);

    const double dt = 0.001;
    const int ctrl_every = static_cast<int>(std::lround(ctrl.config().control_dt() / dt));
    const double timeout = 60.0 * (opt.laps + 1);
    std::vector<double> laps, solve_ms;
    double last_gate = -1.0, prev_side = 0.0, min_clear = 1e9, max_v = 0.0, slow_since = 0.0;
    int doo = 0, failures = 0;
    std::string status = "TIMEOUT", hits;
    double gone_clearance = 1e9;  // From where the missing cones were
    mpc::VehicleState st, frozen;
    double lost_heading = 0.0;   // Drift of the pose estimate since the start of the gap
    Eigen::Vector2d lost_offset{0.0, 0.0};
    Eigen::Vector2d last_pos{0.0, 0.0};
    double a_cmd = 0.0;

    for (long i = 0; i * dt < timeout; ++i) {
        const double t = i * dt;
        car.forwardIntegrate(dt, grip);
        const Eigen::Vector3d pos = car.getPosition(), vel = car.getVelocity();
        const double yaw = car.getOrientation().z();

        while (steer_delay.availableDeadTime(t)) car.setSteeringSetpointFront(steer_delay.getOldest());
        if (opt.actuators) {
            const actuators::WheelForces f = plant.advance(t);
            const double k = 0.5 / act_cfg.torqueToForce();
            torque_delay.addVal(Wheels{k * f.front, k * f.front, k * f.rear, k * f.rear, t}, t);
        }
        while (torque_delay.availableDeadTime(t)) car.setMaxTorques(torque_delay.getOldest());

        double clearance = 1e9;
        for (size_t c = 0; c < cones.size(); ++c) {
            if ((cones[c].p - pos.head<2>()).squaredNorm() > 9.0) continue;
            clearance = std::min(clearance, coneClearance(cones[c].p, pos, yaw));
            if (!cones[c].hit && coneHit(cones[c].p, pos, yaw)) {
                cones[c].hit = true;
                ++doo;
                mpc::FrenetTrack ref = truth_track;
                auto [s, ey, ep, k] = ref.cartesianToFrenet(cones[c].p.x(), cones[c].p.y(), 0.0);
                char buf[48];
                std::snprintf(buf, sizeof buf, " %s@%.0fm", ey > 0 ? "L" : "R", s);
                hits += buf;
            }
        }
        min_clear = std::min(min_clear, clearance);
        for (const auto& p : gone) gone_clearance = std::min(gone_clearance, coneClearance(p, pos, yaw));
        max_v = std::max(max_v, vel.x());

        travelled += dt * std::hypot(vel.x(), vel.y());
        if (opt.chain != "truth" && i % 10 == 0) {
            const planner::Pose here{pos.x(), pos.y(), yaw};
            poses.emplace_back(t, here);
            while (poses.front().first < t - 1.0) poses.pop_front();
            perception.sample(t, here, true_cones);
            sim::Scan scan;
            bool fresh = false;
            while (perception.receive(t, scan)) {
                if (opt.gap > 0.0 && t >= opt.gap_start && std::fmod(t - opt.gap_start, 15.0) < opt.gap) continue;
                auto at = std::min_element(poses.begin(), poses.end(), [&](const auto& a, const auto& b) {
                    return std::abs(a.first - scan.stamp) < std::abs(b.first - scan.stamp);
                });
                if (cone_map.addScan(at->second, scan.detections, scan.view) >= 2 && !known) ctrl.setConesSeen(scan.stamp);
                fresh = true;
            }
            const auto t0 = std::chrono::steady_clock::now();
            if (fresh && planner.update(cone_map.confirmed(), here)) {
                const auto t1 = std::chrono::steady_clock::now();
                if (planner_log.is_open()) {
                    const auto& e = planner.track();
                    auto dump = [&](const char* kind, const Eigen::Vector2d& p, double info) {
                        planner_log << t << ',' << e.revision << ',' << e.closed << ',' << kind << ',' << p.x() << ',' << p.y() << ',' << info << '\n';
                    };
                    dump("car", pos.head<2>(), yaw);
                    for (const auto& p : e.centerline) dump("centre", p, 0);
                    for (const auto& p : e.left) dump("left", p, 0);
                    for (const auto& p : e.right) dump("right", p, 0);
                    for (const auto& c : cone_map.confirmed()) dump("cone", c.position, c.left_log_odds);
                }
                const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
                if (!known) {
                    const auto& e = planner.track();
                    ctrl.updateTrack(e.centerline, e.closed, e.left, e.right);
                    max_swap_ms = std::max(max_swap_ms, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count());
                }
                mpc::FrenetTrack ref = truth_track;
                planner_report.judge(planner.track(), lms, truth_track,
                                     std::get<0>(ref.cartesianToFrenet(pos.x(), pos.y(), yaw)), pos.head<2>(), travelled, ms);
            }
        }

        // Start/finish gate
        const Eigen::Vector2d g = gate_b - gate_a, r = pos.head<2>() - gate_a;
        const double side = g.x() * r.y() - g.y() * r.x(), along = r.dot(g) / g.squaredNorm();
        if (prev_side * side < 0.0 && along > 0.0 && along < 1.0) {
            if (last_gate >= 0.0) laps.push_back(t - last_gate);
            last_gate = t;
        }
        prev_side = side;
        if (static_cast<int>(laps.size()) >= opt.laps) { status = "OK"; break; }

        if (std::hypot(vel.x(), vel.y()) > 0.3) slow_since = t;
        if (t - slow_since > 5.0) { status = "STUCK"; break; }

        if (i % ctrl_every) continue;
        st.t = t;
        st.x = pos.x() + opt.noise * 0.02 * gauss(rng);
        st.y = pos.y() + opt.noise * 0.02 * gauss(rng);
        st.psi = yaw + opt.noise * 0.005 * gauss(rng);
        st.v = std::hypot(vel.x(), vel.y()) + opt.noise * 0.05 * gauss(rng);
        st.beta = vel.x() > 1.0 ? std::atan2(vel.y(), vel.x()) : 0.0;
        st.yaw_rate = car.getAngularVelocity().z() + opt.noise * 0.02 * gauss(rng);
        if (opt.gap > 0.0 && opt.gap_drift != 0.0) {
            // Dead reckoning: every step is taken in a slightly wrong direction, until the cones are back
            const double into = t < opt.gap_start ? 1e9 : std::fmod(t - opt.gap_start, 15.0);
            if (into < opt.gap) {
                const int turn = static_cast<int>((t - opt.gap_start) / 15.0) % 2 ? -1 : 1;
                lost_heading = turn * opt.gap_drift * M_PI / 180.0 * into;
                const Eigen::Vector2d d = pos.head<2>() - last_pos;
                lost_offset += Eigen::Rotation2Dd(lost_heading) * d - d;
            } else {
                lost_heading = 0.0;
                lost_offset.setZero();
            }
            last_pos = pos.head<2>();
            st.x += lost_offset.x();
            st.y += lost_offset.y();
            st.psi += lost_heading;
        }
        if (opt.tf_loss >= 0.0 && t >= opt.tf_loss) st = frozen; else frozen = st;

        auto res = ctrl.step(st, t);
        if (res.status == mpc::StepStatus::NOT_READY) {
            slow_since = t;
            if (t > 5.0) { status = "NO_TRACK"; break; }
            continue;
        }
        if (res.status == mpc::StepStatus::HOLD) hold_time += ctrl.config().control_dt();
        if (res.status == mpc::StepStatus::SAFE_STOP && status != "SAFE_STOP") {
            status = "SAFE_STOP";
            hits += " [" + ctrl.stopReason() + "]";
        }
        if (ctrl.isStandstill() && vel.x() < 0.1) break;
        failures += res.status == mpc::StepStatus::SOLVER_FAILED;
        solve_ms.push_back(res.solution.solve_time_us / 1000.0);
        const auto& tq = res.command.torques;
        // Same units and order as the ROS message
        steer_delay.addVal(res.command.steering_wheel, t + opt.latency);
        if (opt.actuators) {
            const Wheels now = car.getTorques();
            const double k = act_cfg.torqueToForce();
            act_report.add(ctrl.config(), {k * (now.FL + now.FR), k * (now.RL + now.RR)}, wanted, st.v, st.v * st.yaw_rate);
            wanted = ctrl.accelToForce(res.command.accel, st.v);
            if (opt.aware) {
                allocator.setPlan(t + opt.latency, res.command.plan, st.v);
                wanted = res.command.plan.at(0.0);
            } else {
                allocator.setPlan(t + opt.latency, {0.0, {wanted}}, st.v);
            }
            allocator.setMeasuredBrake(t, plant.brakeForce() / opt.pads);
            plant.command(t + opt.latency, allocator.update(t + opt.latency, opt.health));
        } else {
            torque_delay.addVal(Wheels{tq.fl, tq.fr, tq.rl, tq.rr, t}, t + opt.latency);
        }
        a_cmd = res.command.accel;

        if (!opt.trace.empty()) {
            res.telemetry.time = t;
            res.telemetry.lap_idx = laps.size() + (last_gate >= 0.0);
            logger.logTelemetry(res.telemetry);
            const Eigen::Vector3d acc = car.getAcceleration();
            const Wheels sa = car.getSteeringAngles();
            truth << t << ',' << vel.x() << ',' << vel.y() << ',' << acc.x() << ',' << acc.y() << ','
                  << car.getAngularVelocity().z() << ',' << 0.5 * (sa.FL + sa.FR) << ',' << a_cmd << ','
                  << res.s << ',' << clearance << '\n';
        }
    }

    std::sort(solve_ms.begin(), solve_ms.end());
    std::string lap_txt;
    for (double l : laps) {
        char buf[16];
        std::snprintf(buf, sizeof buf, " %7.3f", l);
        lap_txt += buf;
    }
    std::printf("%-9s %-9s laps%s  doo=%d  clear=%+.3f  vmax=%.1f  solve p99=%.2f max=%.2f ms  fail=%d%s%s\n",
                name.c_str(), status.c_str(), lap_txt.c_str(), doo, min_clear, max_v,
                solve_ms.empty() ? 0.0 : solve_ms[solve_ms.size() * 99 / 100],
                solve_ms.empty() ? 0.0 : solve_ms.back(), failures, hits.empty() ? "" : "  hits:", hits.c_str());
    if (!gone.empty())
        std::printf("%-9s  %zu cones missing at (%.0f, %.0f), passed at %+.2f m from there\n", name.c_str(), gone.size(), gone[0].x(), gone[0].y(), gone_clearance);
    if (opt.actuators) std::printf("%-9s%s\n", name.c_str(), act_report.text().c_str());
    if (!known) std::printf("%-9s  hold %.1f s, new track in at most %.1f ms\n", name.c_str(), hold_time, max_swap_ms);
    if (opt.chain != "truth")
        std::printf("%-9s%s\n", name.c_str(), planner_report.text(lms.left_lane.size() + lms.right_lane.size(), planner.track()).c_str());
    return status == "OK" && doo == 0 ? 0 : 1;
}

} // namespace

int main(int argc, char** argv) {
    Options opt;
    for (int i = 1; i < argc; ++i) {
        std::string key = argv[i];
        if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", key.c_str()); return 2; }
        std::string val = argv[++i];
        if (key == "--track") opt.tracks = val;
        else if (key == "--laps") opt.laps = std::stoi(val);
        else if (key == "--jobs") opt.jobs = std::stoi(val);
        else if (key == "--ws") opt.ws = val;
        else if (key == "--params") opt.params = val;
        else if (key == "--trace") opt.trace = val;
        else if (key == "--grip") opt.grip = std::stod(val);
        else if (key == "--mass") opt.mass = std::stod(val);
        else if (key == "--delay") opt.delay = std::stod(val);
        else if (key == "--noise") opt.noise = std::stod(val);
        else if (key == "--latency") opt.latency = std::stod(val);
        else if (key == "--corridor") opt.corridor = val != "0";
        else if (key == "--tf-loss") opt.tf_loss = std::stod(val);
        else if (key == "--chain") opt.chain = val;
        else if (key == "--range") opt.range = std::stod(val);
        else if (key == "--seed") opt.perception.seed = std::stoi(val);
        else if (key == "--missing") opt.missing = std::stoi(val);
        else if (key == "--cone-noise") opt.perception.noise = std::stod(val);
        else if (key == "--misses") opt.perception.misses = std::stod(val);
        else if (key == "--gap") opt.gap = std::stod(val);
        else if (key == "--gap-drift") opt.gap_drift = std::stod(val);
        else if (key == "--gap-start") opt.gap_start = std::stod(val);
        else if (key == "--ghosts") opt.perception.ghosts = std::stod(val);
        else if (key == "--colours") opt.perception.colours = std::stod(val);
        else if (key == "--colour-swap") opt.perception.colour_swap = std::stod(val);
        else if (key == "--colour-wrong") opt.perception.colour_wrong = std::stod(val);
        else if (key == "--actuators") opt.actuators = val != "0";
        else if (key == "--aware") opt.aware = val != "0";
        else if (key == "--brake-gain") opt.act_truth.brake_gain = std::stod(val);
        else if (key == "--pads") opt.pads = std::stod(val);
        else if (key == "--brake-delay") opt.act_truth.extra_brake_delay = std::stod(val);
        else if (key == "--brake-lag") opt.act_truth.extra_brake_lag = std::stod(val);
        else if (key == "--regen") opt.health.regen = val != "0";
        else if (key == "--set" || key == "--act") {
            for (const auto& kv : split(val)) {
                auto eq = kv.find('=');
                (key == "--act" ? opt.act_overrides : opt.overrides).emplace_back(kv.substr(0, eq), std::stod(kv.substr(eq + 1)));
            }
        } else { std::fprintf(stderr, "unknown option %s\n", key.c_str()); return 2; }
    }
    if (opt.params.empty()) opt.params = opt.ws + "/Min_laptime_MPC/config/mpc_params.yaml";
    if (kGroups.count(opt.tracks)) opt.tracks = kGroups.at(opt.tracks);

    // One process per track
    int running = 0, bad = 0;
    auto reap = [&] { int st = 0; wait(&st); --running; bad += !(WIFEXITED(st) && WEXITSTATUS(st) == 0); };
    for (const auto& name : split(opt.tracks)) {
        if (running >= opt.jobs) reap();
        if (fork() == 0) {
            int rc = 1;
            try { rc = runTrack(name, opt); }
            catch (const std::exception& e) { std::printf("%-9s ERROR %s\n", name.c_str(), e.what()); }
            std::fflush(stdout);
            _exit(rc);
        }
        ++running;
    }
    while (running) reap();
    return bad ? 1 : 0;
}
