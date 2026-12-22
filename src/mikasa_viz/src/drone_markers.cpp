#include "mikasa_viz/drone_markers.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mikasa_viz
{

namespace
{

geometry_msgs::msg::Point rotate(
  const geometry_msgs::msg::Pose & pose, double x, double y, double z)
{
  const auto & q = pose.orientation;
  const double tx = 2.0 * (q.y * z - q.z * y);
  const double ty = 2.0 * (q.z * x - q.x * z);
  const double tz = 2.0 * (q.x * y - q.y * x);
  geometry_msgs::msg::Point p;
  p.x = pose.position.x + x + q.w * tx + (q.y * tz - q.z * ty);
  p.y = pose.position.y + y + q.w * ty + (q.z * tx - q.x * tz);
  p.z = pose.position.z + z + q.w * tz + (q.x * ty - q.y * tx);
  return p;
}

double distance(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

}  // namespace

DroneMarkers::DroneMarkers(const rclcpp::NodeOptions & options)
: Node("drone_markers", options)
{
  const auto names = declare_parameter<std::vector<std::string>>(
    "drones", std::vector<std::string>{"uav_1", "uav_2", "uav_3"});
  const auto topic = declare_parameter<std::string>("odom.topic", "ground_truth/odom");
  const auto colors = declare_parameter<std::vector<double>>(
    "colors", std::vector<double>{1.0, 0.35, 0.0, 0.0, 0.8, 1.0, 1.0, 0.0, 0.8});
  label_ = declare_parameter<std::string>("label", "");
  alpha_ = declare_parameter<double>("alpha", 1.0);
  max_rate_ = declare_parameter<double>("max_rate", 30.0);
  trail_length_ = static_cast<size_t>(declare_parameter<int>("trail.length", 600));
  trail_step_ = declare_parameter<double>("trail.step", 0.05);
  color_by_speed_ = declare_parameter<bool>("trail.color_by_speed", true);
  speed_min_ = declare_parameter<double>("trail.speed_min", 0.0);
  speed_max_ = declare_parameter<double>("trail.speed_max", 2.5);

  const std::string mesh_dir = declare_parameter<std::string>(
    "mesh.dir", "package://mikasa_gz/models/iris_with_standoffs/meshes");
  body_mesh_ = mesh_dir + "/" + declare_parameter<std::string>("mesh.body", "iris.dae");
  prop_cw_mesh_ = mesh_dir + "/" + declare_parameter<std::string>("mesh.prop_cw", "iris_prop_cw.dae");
  prop_ccw_mesh_ = mesh_dir + "/" + declare_parameter<std::string>("mesh.prop_ccw", "iris_prop_ccw.dae");

  body_scale_ = declare_parameter<std::vector<double>>("mesh.body_scale", {1.0, 1.0, 1.0});
  prop_scale_ = declare_parameter<double>("mesh.prop_scale", 1.0);
  if (body_scale_.size() != 3) {
    throw std::runtime_error("mesh.body_scale must be [x, y, z]");
  }

  const auto rotor_xyz = declare_parameter<std::vector<double>>(
    "rotors.position",
    std::vector<double>{0.13, -0.22, 0.023, -0.13, 0.2, 0.023, 0.13, 0.22, 0.023, -0.13, -0.2, 0.023});
  const auto rotor_ccw = declare_parameter<std::vector<bool>>(
    "rotors.ccw", std::vector<bool>{true, true, false, false});
  for (size_t i = 0; i + 2 < rotor_xyz.size() && i / 3 < rotor_ccw.size(); i += 3) {
    rotors_.push_back({rotor_xyz[i], rotor_xyz[i + 1], rotor_xyz[i + 2], rotor_ccw[i / 3]});
  }

  pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("drones/markers", rclcpp::QoS(10));

  drones_.resize(names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    auto & d = drones_[i];
    d.name = names[i];
    const size_t c = (3 * i) % std::max<size_t>(colors.size() - colors.size() % 3, 3);
    d.color = {
      static_cast<float>(colors.size() > c ? colors[c] : 1.0),
      static_cast<float>(colors.size() > c + 1 ? colors[c + 1] : 1.0),
      static_cast<float>(colors.size() > c + 2 ? colors[c + 2] : 1.0),
      static_cast<float>(alpha_)};
    d.sub = create_subscription<nav_msgs::msg::Odometry>(
      "/" + names[i] + "/" + topic, rclcpp::SensorDataQoS(),
      [this, i](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {odom_cb(i, msg);});
  }
}

DroneMarkers::Marker DroneMarkers::make(
  const std::string & frame, const std::string & ns, int id, int type) const
{
  Marker m;
  m.header.frame_id = frame;
  m.ns = ns;
  m.id = id;
  m.type = type;
  m.action = Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = m.scale.y = m.scale.z = 1.0;
  return m;
}

DroneMarkers::Color DroneMarkers::speed_color(double speed, float alpha) const
{
  // blue when slow, through cyan, green and yellow, to red at speed_max
  const double t = std::clamp((speed - speed_min_) / std::max(speed_max_ - speed_min_, 1e-6), 0.0, 1.0);
  const double r = std::clamp(1.5 - std::abs(4.0 * t - 3.0), 0.0, 1.0);
  const double g = std::clamp(1.5 - std::abs(4.0 * t - 2.0), 0.0, 1.0);
  const double b = std::clamp(1.5 - std::abs(4.0 * t - 1.0), 0.0, 1.0);
  Color c;
  c.r = static_cast<float>(r);
  c.g = static_cast<float>(g);
  c.b = static_cast<float>(b);
  c.a = alpha;
  return c;
}

void DroneMarkers::odom_cb(size_t index, const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  auto & d = drones_[index];
  const auto & pose = msg->pose.pose;

  if (d.trail.empty() || distance(d.trail.back().position, pose.position) >= trail_step_) {
    const auto & v = msg->twist.twist.linear;
    d.trail.push_back({pose.position, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z)});
    while (d.trail.size() > trail_length_) {
      d.trail.pop_front();
    }
  }

  const rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);
  if (max_rate_ > 0.0 && d.last_publish.nanoseconds() > 0 &&
    (stamp - d.last_publish).seconds() < 1.0 / max_rate_)
  {
    return;
  }
  d.last_publish = stamp;

  const std::string & frame = msg->header.frame_id;
  const std::string ns = d.name + (label_.empty() ? "" : "/" + label_);
  visualization_msgs::msg::MarkerArray out;

  auto body = make(frame, ns, 0, Marker::MESH_RESOURCE);
  body.header.stamp = msg->header.stamp;
  body.pose = pose;
  body.mesh_resource = body_mesh_;
  body.scale.x = body_scale_[0];
  body.scale.y = body_scale_[1];
  body.scale.z = body_scale_[2];
  body.color.r = d.color[0];
  body.color.g = d.color[1];
  body.color.b = d.color[2];
  body.color.a = d.color[3];
  out.markers.push_back(body);

  for (size_t i = 0; i < rotors_.size(); ++i) {
    const auto & r = rotors_[i];
    auto prop = make(frame, ns, 1 + static_cast<int>(i), Marker::MESH_RESOURCE);
    prop.header.stamp = msg->header.stamp;
    prop.pose.position = rotate(pose, r.x, r.y, r.z);
    prop.pose.orientation = pose.orientation;
    prop.mesh_resource = r.ccw ? prop_ccw_mesh_ : prop_cw_mesh_;
    prop.scale.x = prop.scale.y = prop.scale.z = prop_scale_;
    prop.color.r = prop.color.g = prop.color.b = 0.15f;
    prop.color.a = d.color[3];
    out.markers.push_back(prop);
  }

  auto text = make(frame, ns, 10, Marker::TEXT_VIEW_FACING);
  text.header.stamp = msg->header.stamp;
  text.pose.position = pose.position;
  text.pose.position.z += 0.35;
  text.scale.z = 0.2;
  text.color.r = text.color.g = text.color.b = 1.0f;
  text.color.a = d.color[3];
  text.text = label_.empty() ? d.name : d.name + " " + label_;
  out.markers.push_back(text);

  auto trail = make(frame, ns, 11, Marker::LINE_STRIP);
  trail.header.stamp = msg->header.stamp;
  trail.scale.x = 0.03;
  trail.color.r = d.color[0];
  trail.color.g = d.color[1];
  trail.color.b = d.color[2];
  trail.color.a = 0.8f * d.color[3];
  for (const auto & p : d.trail) {
    trail.points.push_back(p.position);
    if (color_by_speed_) {
      trail.colors.push_back(speed_color(p.speed, trail.color.a));
    }
  }
  if (trail.points.size() >= 2) {
    out.markers.push_back(trail);
  }

  pub_->publish(out);
}

}  // namespace mikasa_viz
