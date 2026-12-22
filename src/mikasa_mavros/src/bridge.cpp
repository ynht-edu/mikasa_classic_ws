#include "mikasa_mavros/bridge.hpp"

#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <chrono>
#include <stdexcept>

namespace mikasa_mavros
{

namespace
{

using Target = mavros_msgs::msg::PositionTarget;

constexpr uint16_t kIgnoreAcceleration = Target::IGNORE_AFX | Target::IGNORE_AFY | Target::IGNORE_AFZ;
constexpr uint16_t kPositionMask =
  Target::IGNORE_VX | Target::IGNORE_VY | Target::IGNORE_VZ | kIgnoreAcceleration | Target::IGNORE_YAW_RATE;
constexpr uint16_t kVelocityMask =
  Target::IGNORE_PX | Target::IGNORE_PY | Target::IGNORE_PZ | kIgnoreAcceleration | Target::IGNORE_YAW;

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion tq(q.x, q.y, q.z, q.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3(tq).getRPY(roll, pitch, yaw);
  return yaw;
}

}  // namespace

Bridge::Bridge(const rclcpp::NodeOptions & options)
: Node("bridge", options), last_setpoint_(0, 0, get_clock()->get_clock_type())
{
  const auto pose_topic = declare_parameter<std::string>("setpoint.pose_topic", "control/pose_setpoint");
  const auto velocity_topic = declare_parameter<std::string>("setpoint.velocity_topic", "control/velocity_setpoint");
  const auto target_topic = declare_parameter<std::string>("setpoint.output_topic", "mavros/setpoint_raw/local");
  const std::string ns = get_namespace();
  const std::string prefix = ns.size() > 1 ? ns.substr(1) + "/" : "";
  frame_ = declare_parameter<std::string>("setpoint.frame", prefix + "odom");
  body_frame_ = declare_parameter<std::string>("setpoint.body_frame", prefix + "base_link");
  const double rate = declare_parameter<double>("setpoint.rate", 20.0);
  timeout_ = declare_parameter<double>("setpoint.timeout", 0.5);
  stop_on_timeout_ = declare_parameter<bool>("setpoint.stop_on_timeout", true);

  const auto takeoff_service = declare_parameter<std::string>("command.takeoff_service", "control/takeoff");
  const auto land_service = declare_parameter<std::string>("command.land_service", "control/land");
  const auto hold_service = declare_parameter<std::string>("command.hold_service", "control/hold");
  const auto arm_service = declare_parameter<std::string>("command.arm_service", "control/arm");
  const auto disarm_service = declare_parameter<std::string>("command.disarm_service", "control/disarm");
  const auto guided_service = declare_parameter<std::string>("command.guided_service", "control/guided");
  default_takeoff_height_ = declare_parameter<double>("command.default_takeoff_height", 1.5);
  land_mode_ = declare_parameter<std::string>("command.land_mode", "LAND");
  hold_mode_ = declare_parameter<std::string>("command.hold_mode", "BRAKE");
  guided_mode_ = declare_parameter<std::string>("command.guided_mode", "GUIDED");

  const auto armed_topic = declare_parameter<std::string>("state.armed_topic", "vehicle/armed");
  const auto mode_topic = declare_parameter<std::string>("state.mode_topic", "vehicle/mode");

  message_ids_ = declare_parameter<std::vector<int64_t>>("stream.message_ids", {32, 30});
  message_rates_ = declare_parameter<std::vector<double>>("stream.rates", {50.0, 50.0});
  if (message_ids_.size() != message_rates_.size()) {
    throw std::invalid_argument("stream.message_ids and stream.rates must have the same size");
  }

  const auto mavros_state = declare_parameter<std::string>("mavros.state_topic", "mavros/state");
  const auto mavros_local_pose = declare_parameter<std::string>(
    "mavros.local_pose_topic", "mavros/local_position/pose");
  const auto mavros_set_mode = declare_parameter<std::string>("mavros.set_mode_service", "mavros/set_mode");
  const auto mavros_arming = declare_parameter<std::string>("mavros.arming_service", "mavros/cmd/arming");
  const auto mavros_takeoff = declare_parameter<std::string>("mavros.takeoff_service", "mavros/cmd/takeoff");
  const auto mavros_message_interval = declare_parameter<std::string>(
    "mavros.message_interval_service", "mavros/set_message_interval");

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  target_pub_ = create_publisher<Target>(target_topic, rclcpp::QoS(10));
  pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    pose_topic, rclcpp::QoS(10), [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {pose_cb(msg);});
  velocity_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    velocity_topic, rclcpp::QoS(10),
    [this](const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {velocity_cb(msg);});
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / std::max(rate, 1.0)), [this]() {stream();});

  armed_pub_ = create_publisher<std_msgs::msg::Bool>(armed_topic, rclcpp::QoS(1).transient_local());
  mode_pub_ = create_publisher<std_msgs::msg::String>(mode_topic, rclcpp::QoS(1).transient_local());
  state_sub_ = create_subscription<mavros_msgs::msg::State>(
    mavros_state, 10, [this](const mavros_msgs::msg::State::ConstSharedPtr msg) {state_cb(msg);});
  local_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    mavros_local_pose, rclcpp::SensorDataQoS(),
    [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {local_pose_cb(msg);});

  set_mode_client_ = create_client<mavros_msgs::srv::SetMode>(mavros_set_mode);
  arming_client_ = create_client<mavros_msgs::srv::CommandBool>(mavros_arming);
  takeoff_client_ = create_client<mavros_msgs::srv::CommandTOL>(mavros_takeoff);
  message_interval_client_ = create_client<mavros_msgs::srv::MessageInterval>(mavros_message_interval);
  rate_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {request_message_rates();});

  using Request = Trigger::Request::SharedPtr;
  using Response = Trigger::Response::SharedPtr;
  takeoff_srv_ = create_service<Takeoff>(
    takeoff_service, [this](const Takeoff::Request::SharedPtr req, Takeoff::Response::SharedPtr res) {
      takeoff(req->height, *res);
    });
  land_srv_ = create_service<Trigger>(land_service, [this](Request, Response res) {set_mode(land_mode_, *res);});
  hold_srv_ = create_service<Trigger>(hold_service, [this](Request, Response res) {set_mode(hold_mode_, *res);});
  guided_srv_ = create_service<Trigger>(guided_service, [this](Request, Response res) {set_mode(guided_mode_, *res);});
  arm_srv_ = create_service<Trigger>(arm_service, [this](Request, Response res) {arming(true, *res);});
  disarm_srv_ = create_service<Trigger>(disarm_service, [this](Request, Response res) {arming(false, *res);});

  RCLCPP_INFO(get_logger(), "setpoints in frame %s -> %s", frame_.c_str(), target_topic.c_str());
}

std::optional<Target> Bridge::from_pose(const geometry_msgs::msg::PoseStamped & msg)
{
  geometry_msgs::msg::PoseStamped local = msg;
  if (!msg.header.frame_id.empty() && msg.header.frame_id != frame_) {
    try {
      local.header.stamp = builtin_interfaces::msg::Time();
      local = tf_buffer_->transform(local, frame_);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "pose setpoint: %s", ex.what());
      return std::nullopt;
    }
  }

  Target t;
  t.coordinate_frame = Target::FRAME_LOCAL_NED;
  t.type_mask = kPositionMask;
  t.position.x = local.pose.position.x;
  t.position.y = local.pose.position.y;
  t.position.z = local.pose.position.z;
  t.yaw = static_cast<float>(yaw_of(local.pose.orientation));
  return t;
}

std::optional<Target> Bridge::from_velocity(const geometry_msgs::msg::TwistStamped & msg)
{
  if (msg.header.frame_id == body_frame_) {
    // the flight controller rotates body velocities with its own attitude, no tf needed
    Target t;
    t.coordinate_frame = Target::FRAME_BODY_NED;
    t.type_mask = kVelocityMask;
    t.velocity = msg.twist.linear;
    t.yaw_rate = static_cast<float>(msg.twist.angular.z);
    return t;
  }

  geometry_msgs::msg::Vector3Stamped linear;
  linear.header.frame_id = msg.header.frame_id;
  linear.vector = msg.twist.linear;
  geometry_msgs::msg::Vector3Stamped angular;
  angular.header.frame_id = msg.header.frame_id;
  angular.vector = msg.twist.angular;

  if (!msg.header.frame_id.empty() && msg.header.frame_id != frame_) {
    try {
      linear = tf_buffer_->transform(linear, frame_);
      angular = tf_buffer_->transform(angular, frame_);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "velocity setpoint: %s", ex.what());
      return std::nullopt;
    }
  }

  Target t;
  t.coordinate_frame = Target::FRAME_LOCAL_NED;
  t.type_mask = kVelocityMask;
  t.velocity = linear.vector;
  t.yaw_rate = static_cast<float>(angular.vector.z);
  return t;
}

void Bridge::pose_cb(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
  if (auto target = from_pose(*msg)) {
    target_ = target;
    setpoint_mode_ = SetpointMode::Position;
    last_setpoint_ = now();
    stopped_ = false;
    publish_target(*target_);
  }
}

void Bridge::velocity_cb(const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg)
{
  if (auto target = from_velocity(*msg)) {
    target_ = target;
    setpoint_mode_ = SetpointMode::Velocity;
    last_setpoint_ = now();
    stopped_ = false;
    publish_target(*target_);
  }
}

void Bridge::stream()
{
  if (!target_ || stopped_) {
    return;
  }

  if ((now() - last_setpoint_).seconds() <= timeout_) {
    publish_target(*target_);
    return;
  }

  if (setpoint_mode_ == SetpointMode::Velocity && stop_on_timeout_) {
    Target stop;
    stop.coordinate_frame = Target::FRAME_LOCAL_NED;
    stop.type_mask = kVelocityMask;
    publish_target(stop);
    RCLCPP_WARN(get_logger(), "velocity setpoint timed out, commanded stop");
  } else if (setpoint_mode_ == SetpointMode::Position) {
    RCLCPP_INFO(get_logger(), "pose setpoint stopped updating, holding last target");
  }
  stopped_ = true;
}

void Bridge::publish_target(const Target & target)
{
  Target out = target;
  out.header.stamp = now();
  out.header.frame_id = frame_;
  target_pub_->publish(out);
}

void Bridge::local_pose_cb(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
  local_z_ = msg->pose.position.z;
}

void Bridge::state_cb(const mavros_msgs::msg::State::ConstSharedPtr msg)
{
  if (msg->connected && !connected_) {
    // the flight controller forgets message rates on reboot, so ask again on every new connection
    rates_pending_ = true;
    rate_attempts_ = 0;
  }
  connected_ = msg->connected;

  if (msg->armed && !armed_) {
    arming_z_ = local_z_;
  }
  if (!has_state_ || msg->armed != armed_) {
    std_msgs::msg::Bool armed;
    armed.data = msg->armed;
    armed_pub_->publish(armed);
  }
  if (!has_state_ || msg->mode != mode_) {
    std_msgs::msg::String mode;
    mode.data = msg->mode;
    mode_pub_->publish(mode);
  }
  has_state_ = true;
  armed_ = msg->armed;
  mode_ = msg->mode;
}

void Bridge::request_message_rates()
{
  const int max_attempts = 5;
  if (!rates_pending_ || !message_interval_client_->service_is_ready()) {
    return;
  }
  rates_pending_ = false;
  if (++rate_attempts_ > max_attempts) {
    RCLCPP_ERROR(get_logger(), "flight controller kept rejecting message rates, giving up");
    return;
  }

  for (size_t i = 0; i < message_ids_.size(); ++i) {
    auto request = std::make_shared<mavros_msgs::srv::MessageInterval::Request>();
    request->message_id = static_cast<uint32_t>(message_ids_[i]);
    request->message_rate = static_cast<float>(message_rates_[i]);
    message_interval_client_->async_send_request(
      request, [this, request](rclcpp::Client<mavros_msgs::srv::MessageInterval>::SharedFuture future) {
        if (future.get()->success) {
          RCLCPP_INFO(
            get_logger(), "message %u at %.0f Hz", request->message_id, request->message_rate);
        } else {
          RCLCPP_WARN(get_logger(), "flight controller rejected rate for message %u, retrying", request->message_id);
          rates_pending_ = true;
        }
      });
  }
}

void Bridge::set_mode(const std::string & mode, Trigger::Response & response)
{
  if (!set_mode_client_->service_is_ready()) {
    response.success = false;
    response.message = "mavros set_mode not ready";
    return;
  }
  auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
  request->custom_mode = mode;
  set_mode_client_->async_send_request(
    request, [this, mode](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
      if (!future.get()->mode_sent) {
        RCLCPP_WARN(get_logger(), "flight controller rejected mode %s", mode.c_str());
      }
    });
  response.success = true;
  response.message = mode + " requested";
}

void Bridge::arming(bool arm, Trigger::Response & response)
{
  if (!arming_client_->service_is_ready()) {
    response.success = false;
    response.message = "mavros arming not ready";
    return;
  }
  auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
  request->value = arm;
  arming_client_->async_send_request(
    request, [this, arm](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future) {
      if (!future.get()->success) {
        RCLCPP_WARN(get_logger(), "flight controller rejected %s", arm ? "arm" : "disarm");
      }
    });
  response.success = true;
  response.message = arm ? "arm requested" : "disarm requested";
}

void Bridge::takeoff(double height, Takeoff::Response & response)
{
  if (!takeoff_client_->service_is_ready()) {
    response.success = false;
    response.message = "mavros takeoff not ready";
    return;
  }
  if (!local_z_) {
    response.success = false;
    response.message = "no local position yet";
    return;
  }

  // ardupilot measures the takeoff altitude from where the vehicle armed
  const double height_since_arming = arming_z_ ? *local_z_ - *arming_z_ : 0.0;
  const double climb = height > 0.0 ? height : default_takeoff_height_;
  const double altitude = height_since_arming + climb;

  auto request = std::make_shared<mavros_msgs::srv::CommandTOL::Request>();
  request->altitude = static_cast<float>(altitude);
  takeoff_client_->async_send_request(
    request, [this](rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedFuture future) {
      if (!future.get()->success) {
        RCLCPP_WARN(get_logger(), "flight controller rejected takeoff");
      }
    });
  response.success = true;
  response.message = "takeoff " + std::to_string(climb) + " m up, " + std::to_string(altitude) +
    " m above the arming point, requested";
}

}  // namespace mikasa_mavros
