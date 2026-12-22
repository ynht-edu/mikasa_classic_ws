#pragma once

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <array>
#include <deque>
#include <string>
#include <vector>

namespace mikasa_viz
{

class DroneMarkers : public rclcpp::Node
{
public:
  explicit DroneMarkers(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Marker = visualization_msgs::msg::Marker;
  using Color = Marker::_color_type;

  struct Rotor
  {
    double x, y, z;
    bool ccw;
  };

  struct TrailPoint
  {
    geometry_msgs::msg::Point position;
    double speed;
  };

  struct Drone
  {
    std::string name;
    std::array<float, 4> color;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub;
    std::deque<TrailPoint> trail;
    rclcpp::Time last_publish{0, 0, RCL_ROS_TIME};
  };

  void odom_cb(size_t index, const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  Marker make(const std::string & frame, const std::string & ns, int id, int type) const;
  Color speed_color(double speed, float alpha) const;

  std::vector<Drone> drones_;
  std::vector<Rotor> rotors_;
  std::string label_;
  std::string body_mesh_;
  std::string prop_cw_mesh_;
  std::string prop_ccw_mesh_;
  std::vector<double> body_scale_;
  double prop_scale_{1.0};
  double alpha_;
  double max_rate_;
  size_t trail_length_;
  double trail_step_;
  bool color_by_speed_;
  double speed_min_;
  double speed_max_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_;
};

}  // namespace mikasa_viz
