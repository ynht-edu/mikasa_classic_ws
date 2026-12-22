#pragma once

#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/srv/set_entity_pose.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

namespace mikasa_transport
{

class ScenarioNode : public rclcpp::Node
{
public:
  explicit ScenarioNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  enum class Stage { Settle, Detach, PlaceBeam, WaitPlaced, Running };

  void onTimer();
  void placeBeam();
  void publishPrompt(const std::string & text);

  Stage stage_{Stage::Settle};
  rclcpp::Time stage_start_;
  std::vector<bool> detached_;

  double settle_time_{3.0};
  std::string beam_model_;
  std::vector<double> beam_nominal_;
  double beam_offset_lat_{0.0};
  double beam_yaw_deg_{0.0};
  std::string initial_prompt_;
  bool switch_enabled_{false};
  std::string switch_prompt_;
  double switch_delay_{3.0};

  std::optional<rclcpp::Time> transport_since_;
  bool switched_{false};

  std::vector<rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr> detach_pubs_;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> latch_state_subs_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr prompt_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr phase_sub_;
  rclcpp::Client<ros_gz_interfaces::srv::SetEntityPose>::SharedPtr set_pose_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mikasa_transport
