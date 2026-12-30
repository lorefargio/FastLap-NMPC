#ifndef ETDV_MPC_UTILS_HPP
#define ETDV_MPC_UTILS_HPP

#include <vector>
#include <string>
#include <utility>
#include <Eigen/Dense>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace mpc {
namespace utils {

/**
 * @brief Extracts 2D (x, y) points from a MarkerArray message.
 */
std::pair<std::vector<double>, std::vector<double>>
extractPointsFromMarkerArray(const visualization_msgs::msg::MarkerArray::SharedPtr msg);

/**
 * @brief Creates a Marker representing the track reference trajectory.
 */
visualization_msgs::msg::Marker createReferencePathMarker(
    const std::vector<double>& xs, 
    const std::vector<double>& ys, 
    rclcpp::Time now);

/**
 * @brief Creates a Marker representing the MPC predicted horizon trajectory.
 */
visualization_msgs::msg::Marker createPredictedPathMarker(
    const std::vector<double>& xs, 
    const std::vector<double>& ys, 
    rclcpp::Time now);

/**
 * @brief Creates a SPHERE_LIST Marker representing discrete predicted horizon states ("pallini").
 * Color shifts smoothly from green (stage 1) to amber/yellow (stage N).
 */
visualization_msgs::msg::Marker createPredictedSpheresMarker(
    const std::vector<double>& xs, 
    const std::vector<double>& ys, 
    rclcpp::Time now);

/**
 * @brief Creates a SPHERE_LIST Marker representing discrete reference track points ("pallini").
 */
visualization_msgs::msg::Marker createReferenceSpheresMarker(
    const std::vector<double>& xs, 
    const std::vector<double>& ys, 
    rclcpp::Time now);

} // namespace utils
} // namespace mpc

#endif // ETDV_MPC_UTILS_HPP
