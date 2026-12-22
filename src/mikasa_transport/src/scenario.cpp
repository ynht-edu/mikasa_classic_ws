#include "mikasa_transport/scenario.hpp"

#include <algorithm>
#include <cmath>

namespace mikasa_transport
{

ScenarioNode::ScenarioNode(const rclcpp::NodeOptions & options)
: Node("scenario", options)
{
  declare_parameter<std::vector<std::string>>("uavs", {"uav_1", "uav_2"});
  declare_parameter<std::string>("topics.detach", "payload/detach");
  declare_parameter<std::string>("topics.latch_state", "payload/latch_state");
  declare_parameter<std::string>("topics.prompt", "/mission/prompt");
  declare_parameter<std::string>("topics.ready", "/mission/ready");
  declare_parameter<std::string>("topics.phase", "/planning/phase");
  declare_parameter<std::string>("world.set_pose_service", "/world/mikasa_transport/set_pose");
  declare_parameter<double>("startup.settle_time", 3.0);
  declare_parameter<std::string>("beam.model", "mikasa_beam");
  declare_parameter<std::vector<double>>("beam.nominal", {-1.2, 0.0, 0.03});
  declare_parameter<double>("beam.offset_lat", 0.0);
  declare_parameter<double>("beam.yaw_deg", 0.0);
  declare_parameter<std::string>("prompt.initial", "Pick up the beam and place it on the blue pad");
  declare_parameter<bool>("prompt.switch.enabled", false);
  declare_parameter<std::string>("prompt.switch.text", "Pick up the beam and place it on the red pad");
  declare_parameter<double>("prompt.switch.delay", 3.0);

  settle_time_ = get_parameter("startup.settle_time").as_double();
  beam_model_ = get_parameter("beam.model").as_string();
  beam_nominal_ = get_parameter("beam.nominal").as_double_array();
  if (beam_nominal_.size() != 3) {
    throw std::runtime_error("beam.nominal must be [x, y, z]");
  }
  beam_offset_lat_ = get_parameter("beam.offset_lat").as_double();
  beam_yaw_deg_ = get_parameter("beam.yaw_deg").as_double();
  initial_prompt_ = get_parameter("prompt.initial").as_string();
  switch_enabled_ = get_parameter("prompt.switch.enabled").as_bool();
  switch_prompt_ = get_parameter("prompt.switch.text").as_string();
  switch_delay_ = get_parameter("prompt.switch.delay").as_double();

  const auto uav_names = get_parameter("uavs").as_string_array();
  for (size_t i = 0; i < uav_names.size(); ++i) {
    const auto & name = uav_names[i];
    detached_.push_back(false);
    latch_state_subs_.push_back(create_subscription<std_msgs::msg::String>(
      "/" + name + "/" + get_parameter("topics.latch_state").as_string(), 10,
      [this, i](std_msgs::msg::String::ConstSharedPtr msg) {detached_[i] = msg->data == "detached";}));
    detach_pubs_.push_back(create_publisher<std_msgs::msg::Empty>(
      "/" + name + "/" + get_parameter("topics.detach").as_string(), 10));
  }

  const auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
  prompt_pub_ = create_publisher<std_msgs::msg::String>(get_parameter("topics.prompt").as_string(), latched_qos);
  ready_pub_ = create_publisher<std_msgs::msg::Bool>(get_parameter("topics.ready").as_string(), latched_qos);
  phase_sub_ = create_subscription<std_msgs::msg::String>(
    get_parameter("topics.phase").as_string(), latched_qos,
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      if (msg->data == "transport" && !transport_since_) {
        transport_since_ = now();
      }
    });
  set_pose_client_ = create_client<ros_gz_interfaces::srv::SetEntityPose>(
    get_parameter("world.set_pose_service").as_string());

  std_msgs::msg::Bool not_ready;
  not_ready.data = false;
  ready_pub_->publish(not_ready);

  stage_start_ = now();
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(0.2), std::bind(&ScenarioNode::onTimer, this));
}

void ScenarioNode::onTimer()
{
  const double elapsed = (now() - stage_start_).seconds();

  switch (stage_) {
    case Stage::Settle:
      if (elapsed > settle_time_) {
        stage_ = Stage::Detach;
        stage_start_ = now();
      }
      break;
    case Stage::Detach:
      if (std::all_of(detached_.begin(), detached_.end(), [](bool d) {return d;})) {
        stage_ = Stage::PlaceBeam;
        stage_start_ = now();
        break;
      }
      for (size_t i = 0; i < detach_pubs_.size(); ++i) {
        if (!detached_[i]) {
          detach_pubs_[i]->publish(std_msgs::msg::Empty());
        }
      }
      break;
    case Stage::PlaceBeam:
      if (set_pose_client_->service_is_ready()) {
        placeBeam();
        stage_ = Stage::WaitPlaced;
      } else {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for %s",
          set_pose_client_->get_service_name());
      }
      break;
    case Stage::WaitPlaced:
      break;
    case Stage::Running:
      if (switch_enabled_ && !switched_ && transport_since_ &&
        (now() - *transport_since_).seconds() > switch_delay_)
      {
        publishPrompt(switch_prompt_);
        switched_ = true;
      }
      break;
  }
}

void ScenarioNode::placeBeam()
{
  auto req = std::make_shared<ros_gz_interfaces::srv::SetEntityPose::Request>();
  req->entity.name = beam_model_;
  req->entity.type = ros_gz_interfaces::msg::Entity::MODEL;
  req->pose.position.x = beam_nominal_[0];
  req->pose.position.y = beam_nominal_[1] + beam_offset_lat_;
  req->pose.position.z = beam_nominal_[2];
  const double half_yaw = 0.5 * beam_yaw_deg_ * M_PI / 180.0;
  req->pose.orientation.z = std::sin(half_yaw);
  req->pose.orientation.w = std::cos(half_yaw);

  set_pose_client_->async_send_request(req,
    [this](rclcpp::Client<ros_gz_interfaces::srv::SetEntityPose>::SharedFuture future) {
      if (!future.get()->success) {
        RCLCPP_ERROR(get_logger(), "set_pose for '%s' failed, retrying", beam_model_.c_str());
        stage_ = Stage::PlaceBeam;
        return;
      }
      RCLCPP_INFO(get_logger(), "beam placed: offset %.3f m, yaw %.1f deg", beam_offset_lat_, beam_yaw_deg_);
      publishPrompt(initial_prompt_);
      std_msgs::msg::Bool ready;
      ready.data = true;
      ready_pub_->publish(ready);
      stage_ = Stage::Running;
    });
}

void ScenarioNode::publishPrompt(const std::string & text)
{
  std_msgs::msg::String msg;
  msg.data = text;
  prompt_pub_->publish(msg);
  RCLCPP_INFO(get_logger(), "prompt: '%s'", text.c_str());
}

}  // namespace mikasa_transport
