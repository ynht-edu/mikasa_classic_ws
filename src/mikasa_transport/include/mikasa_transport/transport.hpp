#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <mikasa_interfaces/srv/takeoff.hpp>

#include "mikasa_transport/min_jerk.hpp"

namespace mikasa_transport
{

enum class Phase
{
  WaitScene,
  Takeoff,
  Approach,
  Descend,
  Latch,
  Lift,
  Transport,
  Place,
  Release,
  Retreat,
  Land,
  Done,
  Hold
};

std::string phaseName(Phase phase);

struct Uav
{
  std::string name;
  Eigen::Vector3d formation_offset{Eigen::Vector3d::Zero()};

  std::optional<Eigen::Vector3d> position_map;
  std::string mode;
  bool armed{false};
  rclcpp::Time last_request{0, 0, RCL_ROS_TIME};

  bool latched{false};
  Eigen::Vector3d grasp_offset{Eigen::Vector3d::Zero()};
  std::optional<rclcpp::Time> in_capture_since;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr armed_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr latch_state_sub;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr setpoint_pub;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attach_pub;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr detach_pub;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr guided_client;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr arm_client;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr land_client;
  rclcpp::Client<mikasa_interfaces::srv::Takeoff>::SharedPtr takeoff_client;
};

struct SceneEstimate
{
  std::vector<Eigen::Vector3d> samples;
  std::optional<Eigen::Vector3d> median() const;
};

class TransportNode : public rclcpp::Node
{
public:
  explicit TransportNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void declareParameters();
  void setupUav(Uav & uav, size_t index);
  void onTimer();

  void stepWaitScene();
  void stepTakeoff();
  void stepApproach();
  void stepDescend();
  void stepLatch();
  void stepLift();
  void stepTransport();
  void stepPlace();
  void stepRelease();
  void stepRetreat();
  void stepLand();

  void enterPhase(Phase phase);
  void startSegment(const FormationPose & goal, double duration);
  bool advanceSegment(double dt);
  void publishSetpoints();
  void publishPaths();
  bool requestDue(Uav & uav);

  double formationError() const;
  double trackingError() const;
  double formationYawFromEyelets() const;
  Eigen::Vector3d slotPosition(const Uav & uav, const FormationPose & pose) const;
  FormationPose padGoal(double height) const;
  bool bothPositionsKnown() const;
  bool everyoneLatched() const;
  bool everyoneReleased() const;
  double elapsedInPhase() const;

  std::array<Uav, 2> uavs_;
  Phase phase_{Phase::WaitScene};
  rclcpp::Time phase_start_;
  rclcpp::Time last_tick_;
  double dt_{0.0};
  std::optional<rclcpp::Time> all_latched_since_;
  std::optional<rclcpp::Time> settled_since_;
  std::optional<rclcpp::Time> released_since_;

  FormationSegment segment_;
  double segment_time_{0.0};
  FormationPose reference_;
  FormationRate reference_rate_;

  SceneEstimate eyelet_1_;
  SceneEstimate eyelet_2_;
  SceneEstimate pad_blue_;
  SceneEstimate pad_red_;
  std::optional<Eigen::Vector3d> eyelet_1_frozen_;
  std::optional<Eigen::Vector3d> eyelet_2_frozen_;
  std::optional<Eigen::Vector3d> pad_blue_frozen_;
  std::optional<Eigen::Vector3d> pad_red_frozen_;
  bool scene_ready_{false};
  std::string target_pad_{"blue"};
  bool replan_requested_{false};

  std::string map_frame_;
  double rate_hz_{20.0};
  double takeoff_height_{0.85};
  double airborne_margin_{0.2};
  double takeoff_tolerance_{0.05};
  double hover_settle_{1.0};
  bool hovering_{false};
  double formation_length_{0.9};
  double coupling_gain_{4.0};
  double abort_error_{0.5};
  double approach_height_{0.72};
  double latch_height_{0.495};
  double cruise_height_{0.9};
  double place_height_{0.495};
  double retreat_height_{0.68};
  double tether_length_{0.45};
  double pivot_height_{0.053};
  double hook_offset_{0.025};
  double capture_radius_{0.1};
  double capture_height_{0.01};
  double capture_settle_{1.0};
  double latch_hold_{1.0};
  double latch_timeout_{20.0};
  std::string attached_state_{"attached"};
  double place_yaw_{0.0};
  double place_tolerance_{0.06};
  double place_settle_{0.8};
  double place_timeout_{15.0};
  double release_hold_{1.5};
  double retreat_distance_{0.8};
  double hurdle_height_{0.25};
  double hurdle_margin_{0.1};
  double duration_approach_{2.0};
  double duration_descend_{1.6};
  double duration_lift_{2.2};
  double duration_transport_{5.5};
  double duration_replan_{4.0};
  double duration_place_{2.4};
  double duration_retreat_{3.0};
  double request_period_{1.0};
  int scene_samples_{10};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr eyelet_1_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr eyelet_2_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr pad_blue_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr pad_red_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr prompt_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr phase_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr formation_error_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mikasa_transport
