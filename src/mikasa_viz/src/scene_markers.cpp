#include "mikasa_viz/scene_markers.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <stdexcept>

namespace mikasa_viz
{

namespace
{

const std::vector<double> kWhite{1.0, 1.0, 1.0};
const std::vector<double> kBeam{0.72, 0.6, 0.45};
const std::vector<double> kTether{0.95, 0.85, 0.15};
const std::vector<double> kHurdle{0.9, 0.52, 0.08};
const std::vector<double> kMat{0.6, 0.6, 0.65};

geometry_msgs::msg::Point toPoint(const Eigen::Vector3d & v)
{
  geometry_msgs::msg::Point p;
  p.x = v.x();
  p.y = v.y();
  p.z = v.z();
  return p;
}

Eigen::Isometry3d toPose(const nav_msgs::msg::Odometry & odom)
{
  const auto & p = odom.pose.pose.position;
  const auto & q = odom.pose.pose.orientation;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(p.x, p.y, p.z);
  pose.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
  return pose;
}

void setPose(visualization_msgs::msg::Marker & marker, const Eigen::Isometry3d & pose)
{
  marker.pose.position = toPoint(pose.translation());
  const Eigen::Quaterniond q(pose.linear());
  marker.pose.orientation.x = q.x();
  marker.pose.orientation.y = q.y();
  marker.pose.orientation.z = q.z();
  marker.pose.orientation.w = q.w();
}

void setScale(visualization_msgs::msg::Marker & marker, double x, double y, double z)
{
  marker.scale.x = x;
  marker.scale.y = y;
  marker.scale.z = z;
}

}  // namespace

SceneMarkers::SceneMarkers(const rclcpp::NodeOptions & options)
: Node("scene_markers", options)
{
  map_frame_ = declare_parameter<std::string>("frames.map", "map");
  readScene();
  subscribe();

  pub_ = create_publisher<MarkerArray>("scene/markers", rclcpp::QoS(10));
  const double rate = declare_parameter<double>("rate", 20.0);
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / std::max(rate, 1.0)), [this]() {publish();});
}

void SceneMarkers::readScene()
{
  beam_length_ = declare_parameter<double>("scene.beam.length", 1.2);
  beam_radius_ = declare_parameter<double>("scene.beam.radius", 0.028);
  pivot_height_ = declare_parameter<double>("scene.tether.pivot_height", 0.043);
  tether_length_ = declare_parameter<double>("scene.tether.length", 0.45);
  latch_offset_ = declare_parameter<double>("scene.uav.latch_offset", 0.23);
  hurdle_position_ = declare_parameter<std::vector<double>>("scene.hurdle.position", {0.0, 0.0, 0.125});
  hurdle_size_ = declare_parameter<std::vector<double>>("scene.hurdle.size", {0.06, 4.0, 0.25});
  mat_position_ = declare_parameter<std::vector<double>>("scene.mat.position", {-1.2, 0.0, 0.001});
  mat_size_ = declare_parameter<std::vector<double>>("scene.mat.size", {0.6, 1.6, 0.002});
  pad_size_ = declare_parameter<double>("scene.pad.size", 0.6);
  for (const auto & name : declare_parameter<std::vector<std::string>>("scene.pads", {"blue", "red"})) {
    const auto xy = declare_parameter<std::vector<double>>("scene.pad." + name + ".position", {0.0, 0.0});
    const auto color = declare_parameter<std::vector<double>>("scene.pad." + name + ".color", {1.0, 1.0, 1.0});
    if (xy.size() != 2) {
      throw std::invalid_argument("scene.pad." + name + ".position needs x and y");
    }
    pads_.push_back({name, Eigen::Vector2d(xy[0], xy[1]), color});
  }

  detection_size_ = declare_parameter<double>("detection.size", 0.14);
  detection_timeout_ = declare_parameter<double>("detection.timeout", 0.5);
  status_position_ = declare_parameter<std::vector<double>>("status.position", {0.0, 0.0, 2.2});
  status_size_ = declare_parameter<double>("status.text_size", 0.16);

  for (const auto & v : {hurdle_position_, hurdle_size_, mat_position_, mat_size_, status_position_}) {
    if (v.size() != 3) {
      throw std::invalid_argument("scene positions and sizes need three values");
    }
  }
}

void SceneMarkers::subscribe()
{
  using String = std_msgs::msg::String;
  const auto sensor_qos = rclcpp::SensorDataQoS();
  const auto latched_qos = rclcpp::QoS(1).transient_local().reliable();

  const auto uavs = declare_parameter<std::vector<std::string>>("uavs", {"uav_1", "uav_2"});
  if (uavs.size() != 2) {
    throw std::invalid_argument("uavs must list exactly two vehicles");
  }
  const auto odom_topic = declare_parameter<std::string>("topics.uav_odom", "ground_truth/odom");
  const auto setpoint_topic = declare_parameter<std::string>("topics.setpoint", "control/pose_setpoint");
  const auto latch_topic = declare_parameter<std::string>("topics.latch_state", "payload/latch_state");
  for (size_t i = 0; i < 2; ++i) {
    const std::string ns = "/" + uavs[i] + "/";
    auto & uav = uavs_[i];
    subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
      ns + odom_topic, sensor_qos,
      [&uav](nav_msgs::msg::Odometry::ConstSharedPtr msg) {uav.pose = toPose(*msg);}));
    subs_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>(
      ns + setpoint_topic, 10, [&uav](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        uav.setpoint = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
      }));
    subs_.push_back(create_subscription<String>(
      ns + latch_topic, 10, [&uav](String::ConstSharedPtr msg) {uav.latched = msg->data == "attached";}));
  }

  subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
    declare_parameter<std::string>("topics.beam_odom", "/payload/ground_truth/odom"), sensor_qos,
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {beam_ = toPose(*msg);}));

  const auto names = declare_parameter<std::vector<std::string>>(
    "detection.names", {"eyelet_1", "eyelet_2", "pad_blue", "pad_red"});
  detections_.resize(names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    auto & detection = detections_[i];
    detection.name = names[i];
    detection.color = declare_parameter<std::vector<double>>("detection." + names[i] + ".color", {1.0, 1.0, 1.0});
    const auto topic = declare_parameter<std::string>("detection." + names[i] + ".topic", names[i]);
    subs_.push_back(create_subscription<geometry_msgs::msg::PointStamped>(
      topic, sensor_qos, [this, &detection](geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
        detection.position = Eigen::Vector3d(msg->point.x, msg->point.y, msg->point.z);
        detection.stamp = now();
      }));
  }

  subs_.push_back(create_subscription<String>(
    declare_parameter<std::string>("topics.phase", "/planning/phase"), latched_qos,
    [this](String::ConstSharedPtr msg) {phase_ = msg->data;}));
  subs_.push_back(create_subscription<std_msgs::msg::Float64>(
    declare_parameter<std::string>("topics.formation_error", "/planning/formation_error"), 10,
    [this](std_msgs::msg::Float64::ConstSharedPtr msg) {formation_error_ = msg->data;}));
  subs_.push_back(create_subscription<String>(
    declare_parameter<std::string>("topics.prompt", "/mission/prompt"), latched_qos,
    [this](String::ConstSharedPtr msg) {onPrompt(msg->data);}));
  subs_.push_back(create_subscription<String>(
    declare_parameter<std::string>("topics.score", "/eval/score"), latched_qos,
    [this](String::ConstSharedPtr msg) {onScore(msg->data);}));
}

void SceneMarkers::onPrompt(const std::string & text)
{
  std::string lower = text;
  std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) {return std::tolower(c);});
  for (const auto & pad : pads_) {
    if (lower.find(pad.name) != std::string::npos) {
      target_pad_ = pad.name;
    }
  }
}

void SceneMarkers::onScore(const std::string & score)
{
  const auto has = [&score](const std::string & line) {return score.find(line) != std::string::npos;};
  if (!has("finished: true")) {
    verdict_ = "running";
  } else {
    verdict_ = has("task_passed: true") ? "PASSED" : "FAILED";
  }
}

void SceneMarkers::publish()
{
  MarkerArray out;
  addStatic(out);
  addBeam(out);
  addFormation(out);
  addDetections(out);
  addStatus(out);
  pub_->publish(out);
}

SceneMarkers::Marker SceneMarkers::make(
  const std::string & ns, int id, int type, const std::vector<double> & color, double alpha) const
{
  Marker m;
  m.header.frame_id = map_frame_;
  m.header.stamp = now();
  m.ns = ns;
  m.id = id;
  m.type = type;
  m.action = Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.color.r = color.at(0);
  m.color.g = color.at(1);
  m.color.b = color.at(2);
  m.color.a = alpha;
  m.lifetime = rclcpp::Duration::from_seconds(1.0);
  return m;
}

void SceneMarkers::addStatic(MarkerArray & out) const
{
  auto hurdle = make("hurdle", 0, Marker::CUBE, kHurdle);
  hurdle.pose.position = toPoint(Eigen::Vector3d(hurdle_position_.data()));
  setScale(hurdle, hurdle_size_[0], hurdle_size_[1], hurdle_size_[2]);
  out.markers.push_back(hurdle);

  auto mat = make("pickup_mat", 0, Marker::CUBE, kMat, 0.6);
  mat.pose.position = toPoint(Eigen::Vector3d(mat_position_.data()));
  setScale(mat, mat_size_[0], mat_size_[1], mat_size_[2]);
  out.markers.push_back(mat);

  for (size_t i = 0; i < pads_.size(); ++i) {
    const auto & pad = pads_[i];
    const bool target = pad.name == target_pad_;
    auto plate = make("pads", static_cast<int>(i), Marker::CUBE, pad.color, target ? 1.0 : 0.35);
    plate.pose.position = toPoint({pad.position.x(), pad.position.y(), 0.003});
    setScale(plate, pad_size_, pad_size_, 0.006);
    out.markers.push_back(plate);
    if (!target) {
      continue;
    }
    auto frame = make("target_pad", 0, Marker::LINE_STRIP, kWhite);
    frame.scale.x = 0.02;
    const double half = 0.5 * pad_size_ + 0.03;
    for (const auto & [x, y] : {std::pair{-1, -1}, {1, -1}, {1, 1}, {-1, 1}, {-1, -1}}) {
      frame.points.push_back(toPoint({pad.position.x() + half * x, pad.position.y() + half * y, 0.01}));
    }
    out.markers.push_back(frame);
  }
}

void SceneMarkers::addBeam(MarkerArray & out) const
{
  if (!beam_) {
    return;
  }
  auto rod = make("beam", 0, Marker::CYLINDER, kBeam);
  setPose(rod, *beam_ * Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitX()));
  setScale(rod, 2.0 * beam_radius_, 2.0 * beam_radius_, beam_length_);
  out.markers.push_back(rod);

  for (int i = 0; i < 2; ++i) {
    const auto & uav = uavs_[i];
    const double side = (i == 0 ? -0.5 : 0.5) * beam_length_;
    const Eigen::Vector3d pivot = *beam_ * Eigen::Vector3d(0.0, side, pivot_height_);
    // a free tether stands up on its springs
    Eigen::Vector3d hook = pivot + beam_->linear() * Eigen::Vector3d(0.0, 0.0, tether_length_);
    if (uav.latched && uav.pose) {
      hook = *uav.pose * Eigen::Vector3d(0.0, 0.0, -latch_offset_);
    }
    auto tether = make("tethers", i, Marker::LINE_STRIP, kTether);
    tether.scale.x = 0.015;
    tether.points = {toPoint(pivot), toPoint(hook)};
    out.markers.push_back(tether);

    auto end = make("hooks", i, Marker::SPHERE, uav.latched ? kTether : kWhite);
    end.pose.position = toPoint(hook);
    setScale(end, 0.05, 0.05, 0.05);
    out.markers.push_back(end);
  }
}

void SceneMarkers::addFormation(MarkerArray & out) const
{
  if (!uavs_[0].setpoint || !uavs_[1].setpoint) {
    return;
  }
  auto line = make("formation_reference", 0, Marker::LINE_STRIP, kWhite, 0.7);
  line.scale.x = 0.012;
  line.points = {toPoint(*uavs_[0].setpoint), toPoint(*uavs_[1].setpoint)};
  out.markers.push_back(line);
}

void SceneMarkers::addDetections(MarkerArray & out) const
{
  for (size_t i = 0; i < detections_.size(); ++i) {
    const auto & d = detections_[i];
    if (!d.position || (now() - d.stamp).seconds() > detection_timeout_) {
      continue;
    }
    auto ball = make("detections", static_cast<int>(i), Marker::SPHERE, d.color, 0.55);
    ball.pose.position = toPoint(*d.position);
    ball.lifetime = rclcpp::Duration::from_seconds(detection_timeout_);
    setScale(ball, detection_size_, detection_size_, detection_size_);
    out.markers.push_back(ball);

    auto label = make("detection_labels", static_cast<int>(i), Marker::TEXT_VIEW_FACING, kWhite);
    label.pose.position = toPoint(*d.position + Eigen::Vector3d(0.0, 0.0, 0.15));
    label.lifetime = ball.lifetime;
    label.scale.z = 0.08;
    label.text = d.name;
    out.markers.push_back(label);
  }
}

void SceneMarkers::addStatus(MarkerArray & out) const
{
  char error[32];
  std::snprintf(error, sizeof(error), "%.1fcm", 100.0 * formation_error_);
  auto text = make("status", 0, Marker::TEXT_VIEW_FACING, kWhite);
  text.pose.position = toPoint(Eigen::Vector3d(status_position_.data()));
  text.scale.z = status_size_;
  text.text = "phase: " + phase_ + "\ntarget: " + target_pad_ + "\nerror: " + error + "\njudge: " + verdict_;
  out.markers.push_back(text);
}

}  // namespace mikasa_viz
