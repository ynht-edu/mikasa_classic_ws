#pragma once

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mikasa_viz
{

class SetpointMarkers : public rclcpp::Node
{
public:
  explicit SetpointMarkers(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Marker = visualization_msgs::msg::Marker;
  using Color = std::array<float, 4>;

  struct Drone
  {
    std::string name;
    Color color;
    std::optional<geometry_msgs::msg::PoseStamped> pose_setpoint;
    std::optional<nav_msgs::msg::Odometry> odom;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
  };

  void pose_cb(size_t index, const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
  void velocity_cb(size_t index, const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg);
  void odom_cb(size_t index, const nav_msgs::msg::Odometry::ConstSharedPtr msg);

  Marker make(
    const Drone & drone, const std::string & frame, const std::string & kind, int type,
    float alpha_scale) const;
  void publish_tracking(const Drone & drone);
  std::optional<geometry_msgs::msg::Point> position_in(const Drone & drone, const std::string & frame);
  std::optional<tf2::Vector3> velocity_in_odom_frame(
    const Drone & drone, const geometry_msgs::msg::TwistStamped & velocity);

  std::vector<Drone> drones_;
  rclcpp::Duration lifetime_{0, 0};
  double sphere_size_;
  double arrow_length_;
  double velocity_scale_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_;
};

}  // namespace mikasa_viz
