#include "mpc_pacsim_node.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <algorithm>
#include <cmath>
#include <csignal>
#include <stdexcept>
#include <iostream>

namespace mpc {

namespace {
constexpr const char* kLandmarksTopic = "/pacsim/track/landmarks";
constexpr const char* kConesSeenTopic = "/planner/cones_seen";  // Time of the last scan that met known cones
}

MPCPacsimNode::MPCPacsimNode() 
    : Node("mpc_pacsim_node"),
      tf_buffer_(this->get_clock()),
      tf_listener_(tf_buffer_)
{
    start_time_ = this->now();
    RCLCPP_INFO(this->get_logger(), "=== Initializing ETDV MPCC PACSim Node ===");

    // Parameter declarations & loading (type-safe for both float and integer YAML values)
    this->declare_parameter("emergency_stop", false);
    this->declare_parameter("log_dir", "MPC_logs");
    this->declare_parameter("centerline_topic", "/pacsim/track/centerline_smoothed");

    ControllerConfig cfg;
    cfg.forEach([this](const char* name, double& value) { value = declareAndGetDoubleParam(name, value); });
    cfg.stop_at_track_end = this->declare_parameter("stop_at_track_end", cfg.stop_at_track_end);

    centerline_topic_ = this->get_parameter("centerline_topic").as_string();
    track_topic_ = this->declare_parameter("track_topic", "");
    odometry_topic_ = this->declare_parameter("odometry_topic", "");

    if (!controller_.init(cfg)) {
        throw std::runtime_error("could not initialize the acados solver");
    }
    std::string log_dir = this->get_parameter("log_dir").as_string();

    // Initialize telemetry logger
    if (!logger_.init(log_dir)) {
        RCLCPP_WARN(this->get_logger(), "Failed to open MPC telemetry logs at %s", log_dir.c_str());
    } else {
        logger_.logMain("=== ETDV MPCC PACSim Node Started ===", 0.0);
        logger_.logMain("Control rate: " + std::to_string(cfg.control_rate) + " Hz", 0.0);
        logger_.logMain("Centerline topic: " + centerline_topic_ + " | Safety margin: " + std::to_string(cfg.safety_margin) +
                        " m | max_lateral_error: " + std::to_string(cfg.max_lateral_error) + " m", 0.0);
        logger_.logMain("Usable grip: lateral " + std::to_string(cfg.mu_lat) + ", drive " + std::to_string(cfg.mu_drive) +
                        ", brake " + std::to_string(cfg.mu_brake) + "; rear axle: lateral " + std::to_string(cfg.mu_rear_lat) +
                        ", longitudinal " + std::to_string(cfg.mu_rear_lon), 0.0);
    }

    RCLCPP_INFO(this->get_logger(), "Config: max_lateral_error=%.2f m | safety_margin=%.2f m | mu_lat=%.2f | centerline=%s",
                cfg.max_lateral_error, cfg.safety_margin, cfg.mu_lat, centerline_topic_.c_str());

    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

    // Publishers
    steering_pub_ = this->create_publisher<pacsim::msg::StampedScalar>(
        "/pacsim/steering_setpoint", 10);
    if (this->declare_parameter("actuators", false)) {
        // Planned force for the allocator of min_laptime_actuators, whose parameters tell how the brake responds
        actuators::ActuatorConfig act;
        act.forEach([this](const char* name, double& value) { value = declareAndGetDoubleParam(name, value); });
        act.wheel_radius = cfg.wheel_radius;
        act.gear_ratio = cfg.gear_ratio;
        act.max_motor_torque = cfg.max_torque_per_wheel;
        controller_.setActuators(act);
        drive_pub_ = this->create_publisher<min_laptime_msgs::msg::DriveCommand>("/mpc/drive_command", 1);
        logger_.logMain("Rear motors and hydraulic brake: " + std::to_string(act.brake_delay) + " s + " +
                        std::to_string(act.brake_lag) + " s, balance " + std::to_string(act.brake_balance), 0.0);
    } else {
        torques_pub_ = this->create_publisher<pacsim::msg::Wheels>("/pacsim/torques_max", 10);
    }
    pred_path_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "/mpc/predicted_path", 1);
    pred_spheres_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "/mpc/predicted_spheres", 1);
    ref_path_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "/mpc/reference_path", latched_qos);
    ref_spheres_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "/mpc/reference_spheres", 1);

    // Vehicle state
    if (odometry_topic_.empty()) {
        velocity_sub_ = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
            "/pacsim/velocity", 10, std::bind(&MPCPacsimNode::velocityCallback, this, std::placeholders::_1));
    } else {
        odometry_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odometry_topic_, 10, std::bind(&MPCPacsimNode::odometryCallback, this, std::placeholders::_1));
    }

    // Track: from the planner, or the true one. In the second case the cones set the corridor, and
    // the centerline too if no other source is chosen.
    if (!track_topic_.empty()) {
        track_sub_ = this->create_subscription<min_laptime_msgs::msg::TrackEstimate>(
            track_topic_, latched_qos, std::bind(&MPCPacsimNode::trackCallback, this, std::placeholders::_1));
        cones_seen_sub_ = this->create_subscription<std_msgs::msg::Header>(
            kConesSeenTopic, 5, [this](const std_msgs::msg::Header::SharedPtr m) {
                controller_.setConesSeen(rclcpp::Time(m->stamp).seconds());
            });
    } else {
        landmarks_sub_ = this->create_subscription<pacsim::msg::Track>(
            kLandmarksTopic, 10, std::bind(&MPCPacsimNode::landmarksCallback, this, std::placeholders::_1));
        if (centerline_topic_ != kLandmarksTopic) {
            centerline_sub_ = this->create_subscription<visualization_msgs::msg::MarkerArray>(
                centerline_topic_, latched_qos,
                std::bind(&MPCPacsimNode::centerlineCallback, this, std::placeholders::_1));
        }
    }
    const std::string sources = "Track from " + (track_topic_.empty() ? centerline_topic_ : track_topic_) +
                                ", state from " + (odometry_topic_.empty() ? "TF and /pacsim/velocity" : odometry_topic_);
    RCLCPP_INFO(this->get_logger(), "%s", sources.c_str());
    logger_.logMain(sources, 0.0);

    // Control timer on the node clock: with use_sim_time a wall timer repeats or skips cycles
    control_timer_ = rclcpp::create_timer(
        this, this->get_clock(), rclcpp::Duration::from_seconds(cfg.control_dt()),
        std::bind(&MPCPacsimNode::controlLoop, this));
    control_timer_->cancel(); // Started once track arrives

    RCLCPP_INFO(this->get_logger(), "✓ ETDV MPCC Node successfully initialized.");
}

MPCPacsimNode::~MPCPacsimNode() {
    double t = (this->now() - start_time_).seconds();
    logger_.logMain("=== ETDV MPCC Node Shutting Down ===", t);
    logger_.close();
}

void MPCPacsimNode::velocityCallback(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg) {
    const auto& twist = msg->twist.twist;
    velocity_time_  = rclcpp::Time(msg->header.stamp).seconds();
    state_.v        = std::hypot(twist.linear.x, twist.linear.y);
    state_.beta     = state_.v > 1.0 ? std::atan2(twist.linear.y, twist.linear.x) : 0.0;
    state_.yaw_rate = twist.angular.z;
    velocity_received_ = true;
}

void MPCPacsimNode::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    const auto& q = msg->pose.pose.orientation;
    const auto& twist = msg->twist.twist;  // In the car frame
    double roll, pitch;
    tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, state_.psi);
    state_.x = msg->pose.pose.position.x;
    state_.y = msg->pose.pose.position.y;
    state_.v = std::hypot(twist.linear.x, twist.linear.y);
    state_.beta = state_.v > 1.0 ? std::atan2(twist.linear.y, twist.linear.x) : 0.0;
    state_.yaw_rate = twist.angular.z;
    pose_time_ = velocity_time_ = rclcpp::Time(msg->header.stamp).seconds();
    velocity_received_ = true;
}

void MPCPacsimNode::startControl(const std::string& source) {
    if (track_received_) return;
    track_received_ = true;
    control_timer_->reset();
    RCLCPP_INFO(this->get_logger(), "✓ Track received from %s (length: %.2f m, closed: %s). Control loop STARTED.",
                source.c_str(), controller_.track().getTrackLength(), controller_.track().isClosed() ? "YES" : "NO");
}

void MPCPacsimNode::trackCallback(const min_laptime_msgs::msg::TrackEstimate::SharedPtr msg) {
    if (msg->header.frame_id != "map") {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Track ignored: frame '%s' is not map",
                              msg->header.frame_id.c_str());
        return;
    }
    const auto points = [](const std::vector<geometry_msgs::msg::Point>& in) {
        std::vector<Eigen::Vector2d> out;
        for (const auto& p : in) out.emplace_back(p.x, p.y);
        return out;
    };
    if (!controller_.updateTrack(points(msg->centerline), msg->closed, points(msg->left), points(msg->right))) return;
    startControl(track_topic_);
    publishReferencePath();
}

void MPCPacsimNode::centerlineCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg) {
    if (!msg || msg->markers.empty()) return;

    auto [xs, ys] = utils::extractPointsFromMarkerArray(msg);
    if (xs.size() < 5 || xs.size() != ys.size()) return;

    if (track_received_ && controller_.track().isClosed()) return;  // The whole lap does not change

    std::string input_frame = msg->markers.front().header.frame_id;
    if (input_frame.empty()) input_frame = "map";

    // If marker points are published in car frame or another frame, transform to map
    if (input_frame != "map") {
        try {
            rclcpp::Time marker_stamp = msg->markers.front().header.stamp;
            geometry_msgs::msg::TransformStamped tf_map_from_input;
            if (tf_buffer_.canTransform("map", input_frame, marker_stamp, tf2::durationFromSec(0.02))) {
                tf_map_from_input = tf_buffer_.lookupTransform("map", input_frame, marker_stamp);
            } else {
                tf_map_from_input = tf_buffer_.lookupTransform("map", input_frame, tf2::TimePointZero);
            }

            tf2::Quaternion q(
                tf_map_from_input.transform.rotation.x,
                tf_map_from_input.transform.rotation.y,
                tf_map_from_input.transform.rotation.z,
                tf_map_from_input.transform.rotation.w);
            tf2::Matrix3x3 rot(q);
            double roll, pitch, yaw;
            rot.getRPY(roll, pitch, yaw);

            const double c = std::cos(yaw);
            const double s = std::sin(yaw);
            const double tx = tf_map_from_input.transform.translation.x;
            const double ty = tf_map_from_input.transform.translation.y;

            for (size_t i = 0; i < xs.size(); ++i) {
                double x_local = xs[i];
                double y_local = ys[i];
                xs[i] = tx + c * x_local - s * y_local;
                ys[i] = ty + s * x_local + c * y_local;
            }
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "Centerline TF lookup failed: %s", ex.what());
            return;
        }
    }

    std::vector<Eigen::Vector2d> centerline;
    for (size_t i = 0; i < xs.size(); ++i) centerline.emplace_back(xs[i], ys[i]);
    if (!controller_.updateTrack(centerline, FrenetTrack::isClosedPath(xs, ys), cached_blue_cones_, cached_yellow_cones_)) return;
    startControl(centerline_topic_);
    publishReferencePath();
}

void MPCPacsimNode::publishReferencePath() {
    if (!controller_.track().isReady()) return;
    std::vector<double> smooth_rx, smooth_ry;
    double tlen = controller_.track().getTrackLength();
    size_t n_samples = static_cast<size_t>(tlen / 0.25) + 1;
    smooth_rx.reserve(n_samples);
    smooth_ry.reserve(n_samples);
    for (size_t i = 0; i < n_samples; ++i) {
        double s_samp = std::min(i * 0.25, tlen);
        auto [rx, ry, rpsi, rkappa] = controller_.track().getReferencePoint(s_samp);
        smooth_rx.push_back(rx);
        smooth_ry.push_back(ry);
    }
    ref_path_pub_->publish(utils::createReferencePathMarker(smooth_rx, smooth_ry, this->now()));
}

void MPCPacsimNode::landmarksCallback(const pacsim::msg::Track::SharedPtr msg) {
    if (!msg || msg->left_lane.size() < 3 || msg->right_lane.size() < 3) return;

    std::vector<Eigen::Vector2d> blue_cones, yellow_cones;
    blue_cones.reserve(msg->left_lane.size());
    yellow_cones.reserve(msg->right_lane.size());

    for (const auto& lm : msg->left_lane) {
        blue_cones.emplace_back(lm.pose.pose.position.x, lm.pose.pose.position.y);
    }
    for (const auto& lm : msg->right_lane) {
        yellow_cones.emplace_back(lm.pose.pose.position.x, lm.pose.pose.position.y);
    }

    // The same map is republished at every perception tick
    if (blue_cones == cached_blue_cones_ && yellow_cones == cached_yellow_cones_) return;
    cached_blue_cones_ = blue_cones;
    cached_yellow_cones_ = yellow_cones;

    // If track is already initialized from centerline, directly update the corridor
    if (controller_.track().isReady() || centerline_topic_ != kLandmarksTopic) {
        controller_.track().setBoundaryCones(blue_cones, yellow_cones);
        return;
    }

    std::vector<double> xs, ys;
    size_t n = blue_cones.size();
    xs.reserve(n);
    ys.reserve(n);

    for (size_t i = 0; i < n; ++i) {
        size_t closest_yellow = 0;
        double min_dist = std::numeric_limits<double>::max();
        for (size_t j = 0; j < yellow_cones.size(); ++j) {
            double dist = (blue_cones[i] - yellow_cones[j]).norm();
            if (dist < min_dist) {
                min_dist = dist;
                closest_yellow = j;
            }
        }
        xs.push_back(0.5 * (blue_cones[i].x() + yellow_cones[closest_yellow].x()));
        ys.push_back(0.5 * (blue_cones[i].y() + yellow_cones[closest_yellow].y()));
    }

    if (controller_.track().build(xs, ys, true, controller_.config().default_track_width, true)) {
        controller_.track().setBoundaryCones(blue_cones, yellow_cones);
        startControl(kLandmarksTopic);
        publishReferencePath();
    }
}

void MPCPacsimNode::controlLoop() {
    auto t_loop_start = std::chrono::steady_clock::now();
    double current_time = (this->now() - start_time_).seconds();

    if (!track_received_ || !velocity_received_ || !controller_.isReady()) {
        return;
    }
    if (this->get_parameter("emergency_stop").as_bool()) {
        controller_.requestSafeStop("emergency_stop parameter");
    }

    // Pose from TF (map -> car). If it is missing the last one is kept: the controller sees its age.
    if (odometry_topic_.empty()) try {
        auto tf = tf_buffer_.lookupTransform("map", "car", tf2::TimePointZero);
        const auto& r = tf.transform.rotation;
        double roll, pitch;
        tf2::Matrix3x3(tf2::Quaternion(r.x, r.y, r.z, r.w)).getRPY(roll, pitch, state_.psi);
        state_.x = tf.transform.translation.x;
        state_.y = tf.transform.translation.y;
        pose_time_ = rclcpp::Time(tf.header.stamp).seconds();
    } catch (const tf2::TransformException &ex) {
        if (pose_time_ < 0.0) return;  // Never localized: nothing to drive on yet
    }

    const double now = this->now().seconds();
    const bool velocity_stale = now - velocity_time_ > controller_.config().state_timeout;
    state_.t = velocity_stale ? velocity_time_ : pose_time_;

    StepResult step = controller_.step(state_, now);

    if (controller_.isWithoutCones() != without_cones_) {
        without_cones_ = !without_cones_;
        const std::string text = without_cones_ ? "No known cones in sight: slowing down" : "Cones in sight again";
        RCLCPP_WARN(this->get_logger(), "%s", text.c_str());
        logger_.logMain(text, current_time);
    }

    if (step.status == StepStatus::SAFE_STOP) {
        publishCommand(step.command);
        if (!stop_logged_) {
            stop_logged_ = true;
            RCLCPP_ERROR(this->get_logger(), "SAFE STOP: %s", controller_.stopReason().c_str());
            logger_.logMain("SAFE STOP: " + controller_.stopReason(), current_time);
        }
        if (controller_.isStandstill()) {
            logger_.logMain("Standstill reached. Shutting down.", current_time);
            rclcpp::shutdown();
        }
        return;
    }
    if (step.status == StepStatus::SOLVER_FAILED) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500,
            "acados solver status %d: applying the fallback command.", step.solution.status);
    }

    auto t_pub_start = std::chrono::steady_clock::now();
    publishCommand(step.command);
    publishVisualizations(step.solution.states, step.s);
    auto t_pub_end = std::chrono::steady_clock::now();

    updateLapTiming(step, current_time);
    step.telemetry.time = current_time;
    step.telemetry.lap_idx = current_lap_idx_;
    logStep(step, current_time);

    // Timing
    const auto& sol = step.solution;
    const double budget_ms = controller_.config().control_dt() * 1000.0;
    double total_loop_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_loop_start).count();
    double solver_ms = sol.solve_time_us / 1000.0;
    double publish_us = std::chrono::duration<double, std::micro>(t_pub_end - t_pub_start).count();
    logger_.logTiming(control_loop_count_, current_time, total_loop_ms, solver_ms, sol.time_lin_ms, sol.time_qp_ms,
                      step.proj_us, step.horizon_us, publish_us, sol.qp_iter, sol.qp_status, sol.status);

    loop_time_sum_ms_ += total_loop_ms;
    max_loop_time_ms_ = std::max(max_loop_time_ms_, total_loop_ms);
    if (total_loop_ms > budget_ms) overruns_count_++;

    if (control_loop_count_ % 100 == 0) {
        publishReferencePath();
        RCLCPP_INFO(this->get_logger(),
            "[PERF #%zu] Loop: %.2f ms (avg: %.2f, max: %.2f) | Solver: %.2f ms | Budget: %.1f ms | Overruns: %zu",
            control_loop_count_, total_loop_ms, loop_time_sum_ms_ / (control_loop_count_ + 1), max_loop_time_ms_,
            solver_ms, budget_ms, overruns_count_);
    }
    control_loop_count_++;
}

void MPCPacsimNode::updateLapTiming(const StepResult& step, double current_time) {
    const double track_len = controller_.track().getTrackLength();
    const double clearance = step.telemetry.min_cone_clearance;
    if (!lap_timer_started_ && state_.v > 0.5) {
        lap_timer_started_ = true;
        lap_start_time_ = current_time;
        current_lap_idx_ = 1;
    }
    if (lap_timer_started_) {
        lap_max_speed_ = std::max(lap_max_speed_, state_.v);
        lap_max_ey_ = std::max(lap_max_ey_, std::abs(step.e_y));
        lap_min_clearance_ = std::min(lap_min_clearance_, clearance);

        // A jump back of s means the start line was crossed
        double lap_time = current_time - lap_start_time_;
        if (step.s < last_s_raw_ - 0.5 * track_len && lap_time > 5.0) {
            RCLCPP_INFO(this->get_logger(),
                "LAP %zu %s: %.3f s | top speed %.2f m/s | max |e_y| %.3f m | min clearance %.3f m",
                current_lap_idx_, current_lap_idx_ == 1 ? "(standing start)" : "(flying)",
                lap_time, lap_max_speed_, lap_max_ey_, lap_min_clearance_);
            current_lap_idx_++;
            lap_start_time_ = current_time;
            lap_max_speed_ = state_.v;
            lap_max_ey_ = std::abs(step.e_y);
            lap_min_clearance_ = clearance;
        }
    }
    last_s_raw_ = step.s;
}

void MPCPacsimNode::logStep(const StepResult& step, double t) {
    const auto& d = step.telemetry;
    logger_.logTelemetry(d);
    logger_.logState(t, d.x, d.y, d.psi, d.v, d.yaw_rate, step.s, d.e_y, d.e_psi, d.progress_pct / 100.0);
    logger_.logControl(t, d.a_lon, d.delta_cmd, d.steer_wheel_cmd, d.t_fl, d.t_fr, d.t_rl, d.t_rr, d.solve_time_us);
    logger_.logDetailed(t, d.x, d.y, d.psi, d.v, d.yaw_rate, step.s, d.e_y, d.e_psi, d.kappa_ref, d.v_end_max,
                        d.a_lon, d.delta_cmd, d.steer_wheel_cmd, d.t_fl, d.t_fr, d.t_rl, d.t_rr,
                        d.solver_status, d.solve_time_us, d.pred_ey_end, d.pred_v_end, d.friction_util_pct / 100.0);
    if (std::abs(d.e_y) > 1.0) {
        logger_.logMain("WARNING: High lateral error e_y = " + std::to_string(d.e_y) + " m | v = " +
                        std::to_string(d.v) + " m/s", t);
    }
}

void MPCPacsimNode::publishCommand(const ControlCommand& cmd) {
    auto stamp = this->now();
    pacsim::msg::StampedScalar steer_msg;
    steer_msg.stamp = stamp;
    steer_msg.value = cmd.steering_wheel;
    steering_pub_->publish(steer_msg);

    if (drive_pub_) {
        min_laptime_msgs::msg::DriveCommand drive;
        drive.header.stamp = stamp;
        drive.speed = state_.v;
        drive.dt = cmd.plan.dt;
        drive.force = cmd.plan.force;
        drive_pub_->publish(drive);
        return;
    }

    pacsim::msg::Wheels torque_msg;
    torque_msg.stamp = stamp;
    torque_msg.fl = cmd.torques.fl;
    torque_msg.fr = cmd.torques.fr;
    torque_msg.rl = cmd.torques.rl;
    torque_msg.rr = cmd.torques.rr;
    torques_pub_->publish(torque_msg);
}

void MPCPacsimNode::publishVisualizations(const std::vector<StateVector>& predicted_states, double current_s) {
    if (!controller_.track().isReady()) return;

    auto stamp = this->now();

    // 1. Predicted Horizon Line & Spheres ("pallini")
    if (!predicted_states.empty()) {
        std::vector<double> x_pred, y_pred;
        x_pred.reserve(predicted_states.size());
        y_pred.reserve(predicted_states.size());

        for (const auto& x_k : predicted_states) {
            double s_rel = x_k[mpcc::X_S]; // Relative distance ahead along prediction horizon
            double ey_k = x_k[mpcc::X_E_Y];
            double epsi_k = x_k[mpcc::X_E_PSI];

            auto [cx, cy, cpsi] = controller_.track().frenetToCartesian(current_s + s_rel, ey_k, epsi_k);
            x_pred.push_back(cx);
            y_pred.push_back(cy);
        }

        pred_path_pub_->publish(utils::createPredictedPathMarker(x_pred, y_pred, stamp));
        pred_spheres_pub_->publish(utils::createPredictedSpheresMarker(x_pred, y_pred, stamp));
    }

    // 2. Centerline at the predicted stations
    std::vector<double> x_ref_horizon, y_ref_horizon;
    for (const auto& x_k : predicted_states) {
        auto [rx, ry, rpsi, rkappa] = controller_.track().getReferencePoint(current_s + x_k[mpcc::X_S]);
        x_ref_horizon.push_back(rx);
        y_ref_horizon.push_back(ry);
    }
    ref_spheres_pub_->publish(utils::createReferenceSpheresMarker(x_ref_horizon, y_ref_horizon, stamp));
}

double MPCPacsimNode::declareAndGetDoubleParam(const std::string& name, double default_val) {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.dynamic_typing = true;
    if (!this->has_parameter(name)) {
        this->declare_parameter(name, rclcpp::ParameterValue(default_val), desc);
    }
    auto param = this->get_parameter(name);
    if (param.get_type() == rclcpp::PARAMETER_DOUBLE) {
        return param.as_double();
    } else if (param.get_type() == rclcpp::PARAMETER_INTEGER) {
        return static_cast<double>(param.as_int());
    }
    return default_val;
}

} // namespace mpc

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    std::shared_ptr<mpc::MPCPacsimNode> node;
    try {
        node = std::make_shared<mpc::MPCPacsimNode>();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("mpc_pacsim_node"), "Startup failed: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    std::signal(SIGINT, [](int) {
        rclcpp::shutdown();
    });

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
