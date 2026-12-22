#include "mikasa_eval/transport_eval.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace mikasa_eval
{

TransportEval::TransportEval(const rclcpp::NodeOptions & options)
: Node("transport_eval", options)
{
  const auto uavs = declare_parameter<std::vector<std::string>>("uavs", {"uav_1", "uav_2"});
  if (uavs.size() != 2) {
    throw std::runtime_error("uavs must list exactly two vehicles");
  }
  const auto uav_odom_topic = declare_parameter<std::string>("topics.uav_odom", "ground_truth/odom");
  const auto latch_topic = declare_parameter<std::string>("topics.latch_state", "payload/latch_state");
  const auto setpoint_topic = declare_parameter<std::string>("topics.setpoint", "control/pose_setpoint");
  const auto beam_topic = declare_parameter<std::string>("topics.beam_odom", "/payload/ground_truth/odom");
  const auto contacts_topic = declare_parameter<std::string>("topics.contacts", "/payload/contacts");
  const auto tension_topics = declare_parameter<std::vector<std::string>>(
    "topics.tension", {"/payload/tether_1/wrench", "/payload/tether_2/wrench"});
  if (tension_topics.size() != 2) {
    throw std::runtime_error("topics.tension must list one topic per vehicle");
  }
  const auto phase_topic = declare_parameter<std::string>("topics.phase", "/planning/phase");
  const auto prompt_topic = declare_parameter<std::string>("topics.prompt", "/mission/prompt");
  const auto event_topic = declare_parameter<std::string>("topics.events", "/eval/events");
  const auto score_topic = declare_parameter<std::string>("topics.score", "/eval/score");

  Rules rules;
  rules.placement_error = declare_parameter<double>("rules.placement_error", rules.placement_error);
  rules.placed_height = declare_parameter<double>("rules.placed_height", rules.placed_height);
  rules.tilt = declare_parameter<double>("rules.tilt_deg", 10.0) * M_PI / 180.0;
  rules.uav_separation = declare_parameter<double>("rules.uav_separation", rules.uav_separation);
  rules.settle_time = declare_parameter<double>("rules.settle_time", rules.settle_time);
  rules.time_limit = declare_parameter<double>("rules.time_limit", rules.time_limit);
  rules.max_duration = declare_parameter<double>("rules.max_duration", rules.max_duration);

  Scene scene;
  beam_name_ = declare_parameter<std::string>("scene.beam.model", "mikasa_beam");
  scene.beam_half_length = 0.5 * declare_parameter<double>("scene.beam.length", 1.256);
  scene.beam_radius = declare_parameter<double>("scene.beam.radius", scene.beam_radius);
  scene.uav_radius = declare_parameter<double>("scene.uav.radius", scene.uav_radius);
  scene.uav_bottom = declare_parameter<double>("scene.uav.bottom", scene.uav_bottom);
  scene.hurdle_x = declare_parameter<double>("scene.hurdle.x", scene.hurdle_x);
  scene.hurdle_half_width = 0.5 * declare_parameter<double>("scene.hurdle.width", 0.06);
  scene.hurdle_height = declare_parameter<double>("scene.hurdle.height", scene.hurdle_height);
  pads_ = declare_parameter<std::vector<std::string>>("scene.pads", {"blue", "red"});
  for (const auto & pad : pads_) {
    const auto xy = declare_parameter<std::vector<double>>("scene.pad." + pad, std::vector<double>{});
    if (xy.size() != 2) {
      throw std::runtime_error("scene.pad." + pad + " must be [x, y]");
    }
    scene.pads[pad] = Eigen::Vector2d(xy[0], xy[1]);
  }
  judge_ = std::make_unique<Judge>(rules, scene);

  const double rate = declare_parameter<double>("output.rate", 1.0);
  output_dir_ = declare_parameter<std::string>("output.dir", "");
  if (!output_dir_.empty()) {
    std::filesystem::create_directories(output_dir_);
    csv_.open(output_dir_ + "/ground_truth.csv");
    csv_ << "t,phase,beam_x,beam_y,beam_z,beam_qx,beam_qy,beam_qz,beam_qw,"
            "uav_1_x,uav_1_y,uav_1_z,uav_2_x,uav_2_y,uav_2_z,"
            "uav_1_zd,uav_2_zd,uav_1_latched,uav_2_latched,tension_1,tension_2\n";
  }

  event_pub_ = create_publisher<std_msgs::msg::String>(event_topic, rclcpp::QoS(50).reliable());
  score_pub_ = create_publisher<std_msgs::msg::String>(score_topic, rclcpp::QoS(1).reliable().transient_local());

  const auto latched = rclcpp::QoS(1).transient_local().reliable();
  subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
    beam_topic, rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {beam_cb(msg);}));
  subs_.push_back(create_subscription<ros_gz_interfaces::msg::Contacts>(
    contacts_topic, rclcpp::SensorDataQoS(),
    [this](const ros_gz_interfaces::msg::Contacts::ConstSharedPtr msg) {contacts_cb(msg);}));
  subs_.push_back(create_subscription<std_msgs::msg::String>(
    phase_topic, latched, [this](const std_msgs::msg::String::ConstSharedPtr msg) {
      judge_->setPhase(msg->data, now().seconds());
    }));
  subs_.push_back(create_subscription<std_msgs::msg::String>(
    prompt_topic, latched, [this](const std_msgs::msg::String::ConstSharedPtr msg) {prompt_cb(msg);}));
  for (size_t i = 0; i < 2; ++i) {
    subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
      "/" + uavs[i] + "/" + uav_odom_topic, rclcpp::SensorDataQoS(),
      [this, i](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const auto & p = msg->pose.pose.position;
        uav_positions_[i] = Eigen::Vector3d(p.x, p.y, p.z);
        judge_->updateUav(i, uav_positions_[i]);
      }));
    subs_.push_back(create_subscription<std_msgs::msg::String>(
      "/" + uavs[i] + "/" + latch_topic, 10, [this, i](const std_msgs::msg::String::ConstSharedPtr msg) {
        latched_[i] = msg->data == "attached";
        judge_->setLatch(i, latched_[i], now().seconds());
      }));
    subs_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>(
      "/" + uavs[i] + "/" + setpoint_topic, 10,
      [this, i](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        setpoint_z_[i] = msg->pose.position.z;
      }));
    subs_.push_back(create_subscription<geometry_msgs::msg::WrenchStamped>(
      tension_topics[i], rclcpp::SensorDataQoS(),
      [this, i](const geometry_msgs::msg::WrenchStamped::ConstSharedPtr msg) {
        const auto & f = msg->wrench.force;
        tension_[i] = std::hypot(f.x, f.y, f.z);
      }));
  }
  score_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(rate, 0.1)), [this]() {publish_score();});
}

void TransportEval::beam_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  const auto & p = msg->pose.pose.position;
  const auto & q = msg->pose.pose.orientation;
  BeamState beam;
  beam.position = Eigen::Vector3d(p.x, p.y, p.z);
  beam.orientation = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized();
  const double t = rclcpp::Time(msg->header.stamp).seconds();
  judge_->updateBeam(beam, t);
  write_row(t, beam);
  flush_events();
  if (judge_->finished() && !reported_) {
    reported_ = true;
    publish_score();
    RCLCPP_INFO(get_logger(), "\n%s", score().c_str());
    if (!output_dir_.empty()) {
      std::ofstream(output_dir_ + "/result.yaml") << score();
      csv_.flush();
    }
  }
}

void TransportEval::contacts_cb(const ros_gz_interfaces::msg::Contacts::ConstSharedPtr msg)
{
  const double t = now().seconds();
  for (const auto & contact : msg->contacts) {
    const bool beam_first = contact.collision1.name.find(beam_name_) != std::string::npos;
    judge_->addContact(beam_first ? contact.collision2.name : contact.collision1.name, t);
  }
}

void TransportEval::prompt_cb(const std_msgs::msg::String::ConstSharedPtr msg)
{
  std::string text = msg->data;
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {return std::tolower(c);});
  for (const auto & pad : pads_) {
    if (text.find(pad) != std::string::npos) {
      judge_->setPad(pad, now().seconds());
      return;
    }
  }
}

void TransportEval::flush_events()
{
  for (const auto & text : judge_->takeEvents()) {
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
    std_msgs::msg::String msg;
    msg.data = text;
    event_pub_->publish(msg);
  }
}

void TransportEval::publish_score()
{
  std_msgs::msg::String msg;
  msg.data = score();
  score_pub_->publish(msg);
}

std::string TransportEval::score() const
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(3);
  out << "finished: " << (judge_->finished() ? "true" : "false") << "\n";
  out << "task_passed: " << (judge_->passed() ? "true" : "false") << "\n";
  out << "time_limit_met: " << (judge_->withinTimeLimit() ? "true" : "false") << "\n";
  out << "pad: " << judge_->pad() << "\n";
  for (const auto & [name, value] : judge_->numbers()) {
    out << name << ": " << value << "\n";
  }
  out << "criteria:\n";
  for (const auto & c : judge_->criteria()) {
    out << "  " << c.name << ": {passed: " << (c.passed ? "true" : "false");
    if (!c.detail.empty()) {
      out << ", detail: \"" << c.detail << "\"";
    }
    out << "}\n";
  }
  return out.str();
}

void TransportEval::write_row(double t, const BeamState & beam)
{
  if (!csv_.is_open() || reported_) {
    return;
  }
  const auto & q = beam.orientation;
  csv_ << std::fixed << std::setprecision(4) << t << "," << judge_->phase() << ","
       << beam.position.x() << "," << beam.position.y() << "," << beam.position.z() << ","
       << q.x() << "," << q.y() << "," << q.z() << "," << q.w();
  for (const auto & p : uav_positions_) {
    csv_ << "," << p.x() << "," << p.y() << "," << p.z();
  }
  csv_ << "," << setpoint_z_[0] << "," << setpoint_z_[1] << "," << latched_[0] << "," << latched_[1]
       << "," << tension_[0] << "," << tension_[1];
  csv_ << "\n";
}

}  // namespace mikasa_eval
