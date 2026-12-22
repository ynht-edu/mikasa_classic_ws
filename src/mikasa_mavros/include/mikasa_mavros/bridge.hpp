#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/command_tol.hpp>
#include <mavros_msgs/srv/message_interval.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <mikasa_interfaces/srv/takeoff.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mikasa_mavros
{

class Bridge : public rclcpp::Node
{
public:
  explicit Bridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Target = mavros_msgs::msg::PositionTarget;
  using Trigger = std_srvs::srv::Trigger;
  using Takeoff = mikasa_interfaces::srv::Takeoff;
  enum class SetpointMode { None, Position, Velocity };

  void pose_cb(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
  void velocity_cb(const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg);
  void stream();
  void publish_target(const Target & target);
  std::optional<Target> from_pose(const geometry_msgs::msg::PoseStamped & msg);
  std::optional<Target> from_velocity(const geometry_msgs::msg::TwistStamped & msg);

  void state_cb(const mavros_msgs::msg::State::ConstSharedPtr msg);
  void request_message_rates();
  void local_pose_cb(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);

  void set_mode(const std::string & mode, Trigger::Response & response);
  void arming(bool arm, Trigger::Response & response);
  void takeoff(double height, Takeoff::Response & response);

  std::string frame_;
  std::string body_frame_;
  double timeout_;
  bool stop_on_timeout_;
  SetpointMode setpoint_mode_{SetpointMode::None};
  std::optional<Target> target_;
  rclcpp::Time last_setpoint_;
  bool stopped_{true};

  std::string land_mode_;
  std::string hold_mode_;
  std::string guided_mode_;
  double default_takeoff_height_;
  std::optional<double> local_z_;
  std::optional<double> arming_z_;

  std::vector<int64_t> message_ids_;
  std::vector<double> message_rates_;
  bool connected_{false};
  bool rates_pending_{false};
  int rate_attempts_{0};

  bool has_state_{false};
  bool armed_{false};
  std::string mode_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr local_pose_sub_;
  rclcpp::Publisher<Target>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr armed_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;
  rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedPtr takeoff_client_;
  rclcpp::Client<mavros_msgs::srv::MessageInterval>::SharedPtr message_interval_client_;
  rclcpp::Service<Takeoff>::SharedPtr takeoff_srv_;
  rclcpp::Service<Trigger>::SharedPtr land_srv_;
  rclcpp::Service<Trigger>::SharedPtr hold_srv_;
  rclcpp::Service<Trigger>::SharedPtr arm_srv_;
  rclcpp::Service<Trigger>::SharedPtr disarm_srv_;
  rclcpp::Service<Trigger>::SharedPtr guided_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr rate_timer_;
};

}  // namespace mikasa_mavros
