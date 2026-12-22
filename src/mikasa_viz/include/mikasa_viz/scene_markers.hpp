#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace mikasa_viz
{

struct UavView
{
  std::optional<Eigen::Isometry3d> pose;
  std::optional<Eigen::Vector3d> setpoint;
  bool latched{false};
};

struct Pad
{
  std::string name;
  Eigen::Vector2d position;
  std::vector<double> color;
};

struct Detection
{
  std::string name;
  std::vector<double> color;
  std::optional<Eigen::Vector3d> position;
  rclcpp::Time stamp;
};

class SceneMarkers : public rclcpp::Node
{
public:
  explicit SceneMarkers(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Marker = visualization_msgs::msg::Marker;
  using MarkerArray = visualization_msgs::msg::MarkerArray;

  void readScene();
  void subscribe();
  void publish();

  void addStatic(MarkerArray & out) const;
  void addBeam(MarkerArray & out) const;
  void addFormation(MarkerArray & out) const;
  void addDetections(MarkerArray & out) const;
  void addStatus(MarkerArray & out) const;

  void onPrompt(const std::string & text);
  void onScore(const std::string & score);

  Marker make(
    const std::string & ns, int id, int type, const std::vector<double> & color, double alpha = 1.0) const;

  std::string map_frame_;
  std::array<UavView, 2> uavs_;
  std::vector<Pad> pads_;
  std::vector<Detection> detections_;
  std::optional<Eigen::Isometry3d> beam_;
  std::string phase_{"-"};
  std::string target_pad_{"-"};
  std::string verdict_{"-"};
  double formation_error_{0.0};

  double beam_length_{1.2};
  double beam_radius_{0.028};
  double pivot_height_{0.043};
  double tether_length_{0.45};
  double latch_offset_{0.23};
  std::vector<double> hurdle_position_;
  std::vector<double> hurdle_size_;
  std::vector<double> mat_position_;
  std::vector<double> mat_size_;
  double pad_size_{0.6};
  double detection_size_{0.14};
  double detection_timeout_{0.5};
  std::vector<double> status_position_;
  double status_size_{0.16};

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::Publisher<MarkerArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mikasa_viz
