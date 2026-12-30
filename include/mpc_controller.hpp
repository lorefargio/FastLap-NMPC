#ifndef ETDV_MPC_CONTROLLER_HPP
#define ETDV_MPC_CONTROLLER_HPP

#include "min_laptime_actuators/actuators.hpp"
#include "acados_mpc_solver.hpp"
#include "frenet_track.hpp"
#include "mpc_logger.hpp"

#include <algorithm>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace mpc {

/** Numeric parameters of the controller. The values live in config/mpc_params.yaml. */
struct ControllerConfig {
    double control_rate = 100.0;          // [Hz]

    // Vehicle
    double vehicle_mass = 230.0;          // [kg]
    double lf = 0.69;                     // CG to front axle [m]
    double lr = 0.84;                     // CG to rear axle [m]
    double wheel_radius = 0.254;          // [m]
    double gear_ratio = 3.0;              // Motor to wheel
    double max_torque_per_wheel = 100.0;  // At the motor [Nm]
    double outer_steering_ratio = 0.23;   // Road wheel angle per steering wheel angle
    double drag_area = 1.368;             // Cd * A [m^2]
    double lift_area = 4.2;               // Cl * A, downwards [m^2]
    double air_density = 1.29;            // [kg/m^3]
    double rolling_resistance = 200.0;    // [N]
    double outline_front = 1.65;          // Outline from the CG [m]
    double outline_rear = 1.05;
    double outline_half_width = 0.60;
    double cone_radius = 0.114;           // [m]
    double cg_height = 0.28;              // [m]
    double aero_front = 0.5;              // Share of the downforce on the front axle

    // Actuator limits
    double max_steering_angle = 0.52;     // Road wheel [rad]
    double max_steering_rate = 1.5;       // Road wheel [rad/s]
    double max_accel = 4.8;               // [m/s^2]
    double min_accel = -8.0;              // [m/s^2]
    double max_jerk = 25.0;               // [m/s^3]

    // Delays from command to effect [s]
    double steering_delay = 0.05;
    double torque_delay = 0.02;

    // Tyre behaviour seen by the prediction model
    double yaw_time_constant = 0.070;     // [s]
    double slip_per_lat_accel = 0.0050;   // [rad/(m/s^2)]
    double understeer_gradient = 0.0005;  // [s^2/m]
    double yaw_excess_filter = 0.05;      // Lag of the estimate of the yaw rate that the steering does not explain [s]
    double yaw_excess_hold = 0.5;         // How long the prediction believes it lasts [s]; 0 = ignored

    // Usable grip
    double mu_lat = 1.05;
    double mu_drive = 0.55;
    double mu_brake = 0.75;
    double mu_rear_lat = 1.05;
    double mu_rear_lon = 1.0;

    // Corridor and speed
    double safety_margin = 0.25;          // Between car side and cones [m]
    double default_track_width = 3.0;     // Without cones [m]
    double max_straight_speed = 25.0;     // [m/s]
    double exploration_grip = 0.8;        // Share of the usable grip while the lap is not closed
    double exploration_speed = 15.0;      // Speed limit while the lap is not closed [m/s]
    double terminal_decel = 4.0;          // Braking assumed beyond the horizon [m/s^2]

    // Cost: reward per metre of progress, regularisation, price of violated constraints
    double w_progress = 1.0;
    double w_lateral = 0.003;
    double w_heading = 2.6;
    double w_accel = 0.002;
    double w_jerk = 0.006;
    double w_steering_rate = 0.9;
    double w_corridor = 900.0;
    double w_grip = 50.0;
    double w_speed = 5.0;

    // Safety
    double max_lateral_error = 3.0;       // [m]
    double state_timeout = 0.10;          // [s]
    double state_lost_timeout = 0.50;     // [s]
    double max_solver_failures = 10.0;
    double emergency_decel = 6.0;         // [m/s^2]
    double cones_timeout = 0.5;           // Without cones for longer: slow down [s]
    double track_end_timeout = 5.0;       // Wait at the end of the known track before giving up [s]
    bool stop_at_track_end = true;  // Open tracks: never drive past the last known point

    double control_dt() const { return 1.0 / control_rate; }
    double wheelbase() const { return lf + lr; }

    // Accelerations per unit of v^2 [1/m], and constant [m/s^2]
    double dragPerV2() const { return 0.5 * air_density * drag_area / vehicle_mass; }
    double loadPerV2() const { return 0.5 * air_density * lift_area / vehicle_mass; }
    /** Steady yaw rate that a steering angle gives, as long as neither axle slides [rad/s] */
    double yawRateOf(double delta, double v) const { return v * std::tan(delta) / (wheelbase() + understeer_gradient * v * v); }
    double rearWeight() const { return lf / wheelbase(); }  // Share of the weight on the rear axle
    double loadTransfer() const { return cg_height / wheelbase(); }  // Load moved to the rear over m a
    double rollingDecel() const { return rolling_resistance / vehicle_mass; }

    /** Calls f(name, value&) for every parameter, so each loader shares one list of names. */
    template <class F>
    void forEach(F&& f) {
        f("control_rate", control_rate);
        f("vehicle_mass", vehicle_mass);
        f("lf", lf);
        f("lr", lr);
        f("wheel_radius", wheel_radius);
        f("gear_ratio", gear_ratio);
        f("max_torque_per_wheel", max_torque_per_wheel);
        f("outer_steering_ratio", outer_steering_ratio);
        f("drag_area", drag_area);
        f("lift_area", lift_area);
        f("air_density", air_density);
        f("rolling_resistance", rolling_resistance);
        f("outline_front", outline_front);
        f("outline_rear", outline_rear);
        f("outline_half_width", outline_half_width);
        f("cone_radius", cone_radius);
        f("cg_height", cg_height);
        f("aero_front", aero_front);
        f("max_steering_angle", max_steering_angle);
        f("max_steering_rate", max_steering_rate);
        f("max_accel", max_accel);
        f("min_accel", min_accel);
        f("max_jerk", max_jerk);
        f("steering_delay", steering_delay);
        f("torque_delay", torque_delay);
        f("yaw_time_constant", yaw_time_constant);
        f("slip_per_lat_accel", slip_per_lat_accel);
        f("understeer_gradient", understeer_gradient);
        f("yaw_excess_filter", yaw_excess_filter);
        f("yaw_excess_hold", yaw_excess_hold);
        f("mu_lat", mu_lat);
        f("mu_drive", mu_drive);
        f("mu_brake", mu_brake);
        f("mu_rear_lat", mu_rear_lat);
        f("mu_rear_lon", mu_rear_lon);
        f("safety_margin", safety_margin);
        f("default_track_width", default_track_width);
        f("max_straight_speed", max_straight_speed);
        f("exploration_grip", exploration_grip);
        f("exploration_speed", exploration_speed);
        f("terminal_decel", terminal_decel);
        f("w_progress", w_progress);
        f("w_lateral", w_lateral);
        f("w_heading", w_heading);
        f("w_accel", w_accel);
        f("w_jerk", w_jerk);
        f("w_steering_rate", w_steering_rate);
        f("w_corridor", w_corridor);
        f("w_grip", w_grip);
        f("w_speed", w_speed);
        f("max_lateral_error", max_lateral_error);
        f("state_timeout", state_timeout);
        f("state_lost_timeout", state_lost_timeout);
        f("max_solver_failures", max_solver_failures);
        f("emergency_decel", emergency_decel);
        f("cones_timeout", cones_timeout);
        f("track_end_timeout", track_end_timeout);
    }
};

struct VehicleState {
    double t = 0.0;                      // Time the state was measured [s]
    double x = 0.0, y = 0.0, psi = 0.0;  // Pose in the map frame
    double v = 0.0;                      // Speed [m/s]
    double yaw_rate = 0.0;               // [rad/s]
    double beta = 0.0;                   // Direction of motion with respect to the car axis [rad]
};

struct WheelTorques {
    double fl = 0.0, fr = 0.0, rl = 0.0, rr = 0.0;
};

struct ControlCommand {
    double steering_wheel = 0.0;  // Steering wheel angle [rad]
    WheelTorques torques;         // Motor torques [Nm]
    double accel = 0.0;           // Acceleration the torques stand for [m/s^2]
    actuators::ForcePlan plan;    // With setActuators(): force wanted from now on, instead of the torques
};

enum class StepStatus {
    OK,             // Solver converged
    SOLVER_FAILED,  // Isolated failure: fallback command returned
    HOLD,           // Braking, still on the path: end of the known track, or no cones for long. Goes on after
    SAFE_STOP,      // Braking to standstill; latched until reset
    NOT_READY       // No track or no solver
};

struct StepResult {
    StepStatus status = StepStatus::NOT_READY;
    ControlCommand command;
    MpcSolveResult solution;
    double s = 0.0;
    double e_y = 0.0;
    utils::MPCLogger::TelemetryData telemetry;
    double proj_us = 0.0;
    double horizon_us = 0.0;
};

/** The controller, free of ROS: same code in the PACSim node and in the offline simulator. */
class MpcController {
public:
    bool init(const ControllerConfig& cfg);

    const ControllerConfig& config() const { return cfg_; }
    FrenetTrack& track() { return track_; }
    const FrenetTrack& track() const { return track_; }
    /**
     * Replaces the track while driving. The previous solution is moved to the new centerline, so
     * the next cycle starts from the same trajectory. An unusable track leaves the old one.
     */
    bool updateTrack(const std::vector<Eigen::Vector2d>& centerline, bool closed,
                     const std::vector<Eigen::Vector2d>& left, const std::vector<Eigen::Vector2d>& right);

    /**
     * Time of the last scan in which known cones were seen. Beyond cones_timeout the pose drifts from
     * the cones, so the car slows down steadily until they are back. Never called: no such check.
     */
    void setConesSeen(double t) { cones_seen_ = std::max(cones_seen_, t); }
    bool isWithoutCones() const { return cones_cap_ < 1e8; }

    /**
     * The car has rear motors and a hydraulic brake behind an ActuatorAllocator. Commands then carry
     * the planned force, and the state is predicted with the response of those actuators.
     */
    void setActuators(const actuators::ActuatorConfig& cfg);

    bool isReady() const { return track_.isReady() && solver_.isInitialized(); }

    /**
     * One control cycle at time `now`. `state` may be older than `now`: it is propagated with
     * the commands already sent. Beyond state_timeout the controller brakes along
     * the track by the predicted state, beyond state_lost_timeout the stop is final.
     */
    StepResult step(const VehicleState& state, double now);

    /** Starts a controlled stop: steering held, constant deceleration, latched. */
    void requestSafeStop(const std::string& reason);
    bool isStopping() const { return !stop_reason_.empty(); }
    bool isStandstill() const { return isStopping() && stop_speed_ <= 0.0; }
    const std::string& stopReason() const { return stop_reason_; }

    /** Force at the ground that gives a net acceleration at speed v [N]. */
    double accelToForce(double accel, double v) const;

    /** Net acceleration at speed v to motor torques: rear-wheel drive, 60/40 four-wheel braking. */
    WheelTorques accelToTorques(double accel, double v) const;

    /** Vehicle state at time t_target, given the commands sent so far. */
    VehicleState predict(const VehicleState& state, double t_target) const;

    /**
     * Highest speed at s from which the car can still take the rest of the centerline, braking
     * with terminal_decel. The optimizer needs it only at the end of its horizon.
     */
    double safeSpeed(double s) const { return lookup(safe_speed_, s); }

    /** Tyre force over usable grip: 1 = on the friction ellipse. */
    double gripUse(double accel, double a_lat, double v) const;
    /** The same for the rear axle alone, with the load that braking takes away from it. */
    double rearGripUse(double accel, double a_lat, double v) const;

private:
    struct SentCommand {
        double t, delta, accel;
    };

    void updateTrackLimits();
    /** Compares the measured yaw rate with the one the commands sent so far should have given. */
    void updateYawExcess(const VehicleState& measured);
    double yawExcessAt(double t_ahead) const { return cfg_.yaw_excess_hold > 0.0 ? yaw_excess_ * std::exp(-t_ahead / cfg_.yaw_excess_hold) : 0.0; }
    /** Command in force at time t: the last one sent before it. */
    double inForce(double t, double SentCommand::*field) const;
    ParamVector stageParameters(double s0, double s_rel, bool terminal, double v_cap, double yaw_excess) const;
    ControlCommand actuate(double delta, double accel, double v, double now);
    ControlCommand stopCommand(double now);
    /** Fills cmd.plan. solved: follow the solution; otherwise ramp to `accel` at once. */
    void planForce(ControlCommand& cmd, double accel, double v, double now, bool solved);

    // While the lap is open the grip is used only in part and the speed is limited
    double gripScale() const { return track_.isClosed() ? 1.0 : cfg_.exploration_grip; }
    double speedLimit() const {
        return track_.isClosed() ? cfg_.max_straight_speed : std::min(cfg_.max_straight_speed, cfg_.exploration_speed);
    }

    ControllerConfig cfg_;
    FrenetTrack track_;
    AcadosMpcSolver solver_;

    // Tables along the track, every kTableStep metres
    std::vector<double> safe_speed_;
    std::vector<double> room_left_, room_right_;  // Free lateral position of the car axis
    double lookup(const std::vector<double>& table, double s) const;
    int track_revision_ = -1;
    bool has_solution_ = false;
    double yaw_model_ = 0.0, yaw_model_t_ = -1.0;  // Yaw rate explained by the steering, and its time
    double yaw_excess_ = 0.0;                      // [rad/s]
    double last_s_ = 0.0;

    bool steered_stop_ = false;      // The stop in progress still follows the track
    VehicleState blind_state_;       // Predicted from the commands while no state arrives
    bool was_blind_ = false;
    std::deque<SentCommand> sent_;  // Commands that may still be on their way to the actuators

    // Twin of the actuators, given the same plans: tells which force is on its way
    struct Twin {
        actuators::ActuatorAllocator allocator;
        actuators::Response brake, motor;       // Hydraulic and motor force [N], at the time of the last state
        std::deque<std::pair<double, double>> planned;  // Acceleration decided for the times before the solution starts
    };
    std::optional<Twin> twin_;

    // Memory between cycles
    double last_delta_ = 0.0;  // Last road wheel angle sent [rad]
    double last_accel_ = 0.0;  // Last acceleration sent [m/s^2]
    int solver_failures_ = 0;
    std::string stop_reason_;
    double cones_seen_ = -1.0;  // [s]; negative = unknown
    double cones_cap_ = 1e9;    // Speed allowed without cones, decreasing with time [m/s]
    bool holding_ = false;     // At the end of the known track
    double moving_at_ = 0.0;   // Last time the car was not waiting there [s]
    double stop_speed_ = 0.0;  // Speed estimate during a safe stop [m/s]
    double last_speed_ = 0.0;
};

} // namespace mpc

#endif // ETDV_MPC_CONTROLLER_HPP
