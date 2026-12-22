#pragma once

#include "mikasa_eval/judge.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/msg/contacts.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace mikasa_eval
{

class TransportEval : public rclcpp::Node
{
public:
  explicit TransportEval(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void beam_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void contacts_cb(const ros_gz_interfaces::msg::Contacts::ConstSharedPtr msg);
  void prompt_cb(const std_msgs::msg::String::ConstSharedPtr msg);
  void flush_events();
  void publish_score();
  std::string score() const;
  void write_row(double t, const BeamState & beam);

  std::unique_ptr<Judge> judge_;
  std::string beam_name_;
  std::vector<std::string> pads_;
  std::array<Eigen::Vector3d, 2> uav_positions_{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  // nan until the planner sends its first setpoint
  std::array<double, 2> setpoint_z_{std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN()};
  std::array<bool, 2> latched_{};
  std::array<double, 2> tension_{};
  bool reported_{false};
  std::string output_dir_;
  std::ofstream csv_;

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr score_pub_;
  rclcpp::TimerBase::SharedPtr score_timer_;
};

}  // namespace mikasa_eval
