#include "mikasa_viz/setpoint_markers.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>

namespace mikasa_viz
{

SetpointMarkers::SetpointMarkers(const rclcpp::NodeOptions & options)
: Node("setpoint_markers", options)
{
  const auto names = declare_parameter<std::vector<std::string>>(
    "drones", std::vector<std::string>{"uav_1", "uav_2", "uav_3"});
  const auto colors = declare_parameter<std::vector<double>>(
    "colors", std::vector<double>{1.0, 0.35, 0.0, 0.0, 0.8, 1.0, 1.0, 0.0, 0.8});
  const auto pose_topic = declare_parameter<std::string>("topics.pose_setpoint", "control/pose_setpoint");
  const auto velocity_topic = declare_parameter<std::string>(
    "topics.velocity_setpoint", "control/velocity_setpoint");
  const auto odom_topic = declare_parameter<std::string>("topics.odom", "ground_truth/odom");
  lifetime_ = rclcpp::Duration::from_seconds(declare_parameter<double>("lifetime", 1.0));
  sphere_size_ = declare_parameter<double>("pose.sphere_size", 0.15);
  arrow_length_ = declare_parameter<double>("pose.arrow_length", 0.4);
  velocity_scale_ = declare_parameter<double>("velocity.scale", 0.5);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("setpoints/markers", rclcpp::QoS(10));

  const size_t palette = std::max<size_t>(colors.size() / 3, 1);
  drones_.resize(names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    auto & d = drones_[i];
    d.name = names[i];
    const size_t c = 3 * (i % palette);
    d.color = {
      static_cast<float>(colors.size() > c ? colors[c] : 1.0),
      static_cast<float>(colors.size() > c + 1 ? colors[c + 1] : 1.0),
      static_cast<float>(colors.size() > c + 2 ? colors[c + 2] : 1.0),
      1.0f};

    const std::string prefix = "/" + names[i] + "/";
    d.pose_sub = create_subscription<geometry_msgs::msg::PoseStamped>(
      prefix + pose_topic, rclcpp::QoS(10),
      [this, i](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {pose_cb(i, msg);});
    d.velocity_sub = create_subscription<geometry_msgs::msg::TwistStamped>(
      prefix + velocity_topic, rclcpp::QoS(10),
      [this, i](const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {velocity_cb(i, msg);});
    d.odom_sub = create_subscription<nav_msgs::msg::Odometry>(
      prefix + odom_topic, rclcpp::SensorDataQoS(),
      [this, i](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {odom_cb(i, msg);});
  }
}

SetpointMarkers::Marker SetpointMarkers::make(
  const Drone & drone, const std::string & frame, const std::string & kind, int type,
  float alpha_scale) const
{
  Marker m;
  m.header.frame_id = frame;
  m.header.stamp = now();
  m.ns = drone.name + "/" + kind;
  m.id = 0;
  m.type = type;
  m.action = Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = m.scale.y = m.scale.z = 1.0;
  m.color.r = drone.color[0];
  m.color.g = drone.color[1];
  m.color.b = drone.color[2];
  m.color.a = drone.color[3] * alpha_scale;
  m.lifetime = lifetime_;
  return m;
}

void SetpointMarkers::pose_cb(size_t index, const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
  auto & d = drones_[index];
  d.pose_setpoint = *msg;
  visualization_msgs::msg::MarkerArray out;

  auto sphere = make(d, msg->header.frame_id, "pose_setpoint", Marker::SPHERE, 0.6f);
  sphere.pose = msg->pose;
  sphere.scale.x = sphere.scale.y = sphere.scale.z = sphere_size_;
  out.markers.push_back(sphere);

  auto heading = make(d, msg->header.frame_id, "pose_setpoint_heading", Marker::ARROW, 0.9f);
  heading.pose = msg->pose;
  heading.scale.x = arrow_length_;
  heading.scale.y = heading.scale.z = sphere_size_ / 3.0;
  out.markers.push_back(heading);

  pub_->publish(out);
  publish_tracking(d);
}

void SetpointMarkers::velocity_cb(
  size_t index, const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg)
{
  const auto & d = drones_[index];
  const auto velocity = velocity_in_odom_frame(d, *msg);
  if (!velocity) {
    return;
  }

  const auto & odom = *d.odom;
  auto arrow = make(d, odom.header.frame_id, "velocity_setpoint", Marker::ARROW, 1.0f);
  const auto & start = odom.pose.pose.position;
  geometry_msgs::msg::Point end;
  end.x = start.x + velocity_scale_ * velocity->x();
  end.y = start.y + velocity_scale_ * velocity->y();
  end.z = start.z + velocity_scale_ * velocity->z();
  arrow.points = {start, end};
  arrow.scale.x = 0.04;
  arrow.scale.y = 0.08;
  arrow.scale.z = 0.12;

  visualization_msgs::msg::MarkerArray out;
  out.markers.push_back(arrow);
  pub_->publish(out);
}

std::optional<tf2::Vector3> SetpointMarkers::velocity_in_odom_frame(
  const Drone & drone, const geometry_msgs::msg::TwistStamped & velocity)
{
  if (!drone.odom) {
    return std::nullopt;
  }
  const auto & odom = *drone.odom;
  const auto & frame = velocity.header.frame_id;
  const tf2::Vector3 v(velocity.twist.linear.x, velocity.twist.linear.y, velocity.twist.linear.z);
  if (frame.empty() || frame == odom.header.frame_id) {
    return v;
  }

  tf2::Quaternion rotation;
  if (frame == odom.child_frame_id) {
    tf2::fromMsg(odom.pose.pose.orientation, rotation);
    return tf2::quatRotate(rotation, v);
  }
  try {
    const auto t = tf_buffer_->lookupTransform(odom.header.frame_id, frame, tf2::TimePointZero);
    tf2::fromMsg(t.transform.rotation, rotation);
    return tf2::quatRotate(rotation, v);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "%s: no rotation %s -> %s: %s", drone.name.c_str(),
      frame.c_str(), odom.header.frame_id.c_str(), ex.what());
    return std::nullopt;
  }
}

void SetpointMarkers::odom_cb(size_t index, const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  drones_[index].odom = *msg;
}

void SetpointMarkers::publish_tracking(const Drone & drone)
{
  if (!drone.pose_setpoint) {
    return;
  }
  const auto & frame = drone.pose_setpoint->header.frame_id;
  const auto position = position_in(drone, frame);
  if (!position) {
    return;
  }
  auto line = make(drone, frame, "tracking", Marker::LINE_LIST, 0.5f);
  line.scale.x = 0.015;
  line.points = {*position, drone.pose_setpoint->pose.position};

  visualization_msgs::msg::MarkerArray out;
  out.markers.push_back(line);
  pub_->publish(out);
}

std::optional<geometry_msgs::msg::Point> SetpointMarkers::position_in(
  const Drone & drone, const std::string & frame)
{
  if (!drone.odom) {
    return std::nullopt;
  }
  const auto & odom = *drone.odom;
  if (frame.empty() || odom.header.frame_id.empty() || odom.header.frame_id == frame) {
    return odom.pose.pose.position;
  }

  geometry_msgs::msg::PointStamped point;
  point.header.frame_id = odom.header.frame_id;
  point.point = odom.pose.pose.position;
  try {
    return tf_buffer_->transform(point, frame).point;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "%s: no transform %s -> %s: %s", drone.name.c_str(),
      odom.header.frame_id.c_str(), frame.c_str(), ex.what());
    return std::nullopt;
  }
}

}  // namespace mikasa_viz
