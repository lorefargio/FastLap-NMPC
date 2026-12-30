#ifndef ETDV_MPC_PACSIM_NODE_HPP
#define ETDV_MPC_PACSIM_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// PACSim Messages
#include "pacsim/msg/stamped_scalar.hpp"
#include "pacsim/msg/wheels.hpp"
#include "pacsim/msg/track.hpp"

#include "min_laptime_msgs/msg/drive_command.hpp"
#include "min_laptime_msgs/msg/track_estimate.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/header.hpp>

// Internal Modules
#include "mpc_controller.hpp"
#include "mpc_logger.hpp"
#include "utils.hpp"

#include <memory>
#include <vector>
#include <string>

namespace mpc {

class MPCPacsimNode : public rclcpp::Node {
public:
    MPCPacsimNode();
    ~MPCPacsimNode();

private:
    // Callbacks
    void centerlineCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg);
    void landmarksCallback(const pacsim::msg::Track::SharedPtr msg);
    void trackCallback(const min_laptime_msgs::msg::TrackEstimate::SharedPtr msg);
    void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void startControl(const std::string& source);
    void velocityCallback(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg);
    void controlLoop();

    // Helpers
    void publishCommand(const ControlCommand& cmd);
    void updateLapTiming(const StepResult& step, double current_time);
    void logStep(const StepResult& step, double current_time);
    void publishVisualizations(const std::vector<StateVector>& predicted_states, double current_s);
    void publishReferencePath();
    double declareAndGetDoubleParam(const std::string& name, double default_val);

    // ROS Publishers
    rclcpp::Publisher<pacsim::msg::StampedScalar>::SharedPtr steering_pub_;
    rclcpp::Publisher<pacsim::msg::Wheels>::SharedPtr torques_pub_;              // One of these two
    rclcpp::Publisher<min_laptime_msgs::msg::DriveCommand>::SharedPtr drive_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pred_path_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pred_spheres_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr ref_path_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr ref_spheres_pub_;

    // ROS Subscribers
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr centerline_sub_;
    rclcpp::Subscription<pacsim::msg::Track>::SharedPtr landmarks_sub_;
    rclcpp::Subscription<min_laptime_msgs::msg::TrackEstimate>::SharedPtr track_sub_;
    rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr cones_seen_sub_;
    bool without_cones_ = false;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velocity_sub_;

    // ROS Timer & Time
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::Time start_time_;

    // TF2
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    MpcController controller_;
    utils::MPCLogger logger_;

    // Vehicle State
    VehicleState state_;
    double pose_time_ = -1.0;
    double velocity_time_ = -1.0;

    std::string centerline_topic_;
    std::string track_topic_;       // Planner output; empty: true track from PACSim
    std::string odometry_topic_;    // State estimate; empty: true state from PACSim

    // Counters & Status Flags
    size_t control_loop_count_ = 0;
    bool velocity_received_ = false;
    bool track_received_ = false;
    bool stop_logged_ = false;

    // Diagnostic & Telemetry Framework State
    size_t current_lap_idx_ = 0;
    double last_s_raw_ = 0.0;
    std::vector<Eigen::Vector2d> cached_blue_cones_;
    std::vector<Eigen::Vector2d> cached_yellow_cones_;

    // Real-Time Lap Timing & Peak Statistics
    double lap_start_time_ = 0.0;
    double lap_max_speed_ = 0.0;
    double lap_max_ey_ = 0.0;
    double lap_min_clearance_ = 999.0;
    bool lap_timer_started_ = false;

    // Timing & Performance Statistics
    double loop_time_sum_ms_ = 0.0;
    double max_loop_time_ms_ = 0.0;
    size_t overruns_count_ = 0;
};

} // namespace mpc

#endif // ETDV_MPC_PACSIM_NODE_HPP
