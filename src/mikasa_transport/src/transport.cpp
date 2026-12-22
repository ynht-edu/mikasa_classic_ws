#include "mikasa_transport/transport.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <limits>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace mikasa_transport
{

using namespace std::chrono_literals;

std::string phaseName(Phase phase)
{
  switch (phase) {
    case Phase::WaitScene: return "wait_scene";
    case Phase::Takeoff: return "takeoff";
    case Phase::Approach: return "approach";
    case Phase::Descend: return "descend";
    case Phase::Latch: return "latch";
    case Phase::Lift: return "lift";
    case Phase::Transport: return "transport";
    case Phase::Place: return "place";
    case Phase::Release: return "release";
    case Phase::Retreat: return "retreat";
    case Phase::Land: return "land";
    case Phase::Done: return "done";
    case Phase::Hold: return "hold";
  }
  return "unknown";
}

std::optional<Eigen::Vector3d> SceneEstimate::median() const
{
  if (samples.empty()) {
    return std::nullopt;
  }
  Eigen::Vector3d out;
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<double> values;
    for (const auto & s : samples) {
      values.push_back(s[axis]);
    }
    const auto mid = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), mid, values.end());
    out[axis] = *mid;
  }
  return out;
}

TransportNode::TransportNode(const rclcpp::NodeOptions & options)
: Node("transport", options)
{
  declareParameters();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  const auto names = get_parameter("uavs").as_string_array();
  if (names.size() != 2) {
    throw std::runtime_error("uavs must list exactly two vehicles");
  }
  for (size_t i = 0; i < 2; ++i) {
    uavs_[i].name = names[i];
    setupUav(uavs_[i], i);
  }

  auto keep_window = [this](SceneEstimate & est, const geometry_msgs::msg::PointStamped & msg) {
      if (msg.header.frame_id != map_frame_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "scene point in frame '%s', expected '%s'", msg.header.frame_id.c_str(), map_frame_.c_str());
        return;
      }
      est.samples.emplace_back(msg.point.x, msg.point.y, msg.point.z);
      if (static_cast<int>(est.samples.size()) > scene_samples_) {
        est.samples.erase(est.samples.begin());
      }
    };

  const auto sensor_qos = rclcpp::SensorDataQoS();
  eyelet_1_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
    get_parameter("topics.eyelet_1").as_string(), sensor_qos,
    [this, keep_window](geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {keep_window(eyelet_1_, *msg);});
  eyelet_2_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
    get_parameter("topics.eyelet_2").as_string(), sensor_qos,
    [this, keep_window](geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {keep_window(eyelet_2_, *msg);});
  pad_blue_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
    get_parameter("topics.pad_blue").as_string(), sensor_qos,
    [this, keep_window](geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {keep_window(pad_blue_, *msg);});
  pad_red_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
    get_parameter("topics.pad_red").as_string(), sensor_qos,
    [this, keep_window](geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {keep_window(pad_red_, *msg);});

  const auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
  prompt_sub_ = create_subscription<std_msgs::msg::String>(
    get_parameter("topics.prompt").as_string(), latched_qos,
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      std::string text = msg->data;
      std::transform(text.begin(), text.end(), text.begin(), ::tolower);
      std::string pad;
      if (text.find("red") != std::string::npos) {
        pad = "red";
      } else if (text.find("blue") != std::string::npos) {
        pad = "blue";
      } else {
        RCLCPP_WARN(get_logger(), "prompt names no known pad: '%s'", msg->data.c_str());
        return;
      }
      if (pad != target_pad_) {
        RCLCPP_INFO(get_logger(), "target pad %s -> %s", target_pad_.c_str(), pad.c_str());
        target_pad_ = pad;
        replan_requested_ = true;
      }
    });

  const bool require_ready = get_parameter("start.require_ready").as_bool();
  scene_ready_ = !require_ready;
  if (require_ready) {
    ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      get_parameter("topics.ready").as_string(), latched_qos,
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if (msg->data && !scene_ready_) {
          eyelet_1_.samples.clear();
          eyelet_2_.samples.clear();
        }
        scene_ready_ = msg->data;
      });
  }

  phase_pub_ = create_publisher<std_msgs::msg::String>(get_parameter("topics.phase").as_string(), latched_qos);
  formation_error_pub_ = create_publisher<std_msgs::msg::Float64>(get_parameter("topics.formation_error").as_string(), 10);

  const double beam_bottom_at_cruise =
    cruise_height_ - hook_offset_ - tether_length_ - pivot_height_;
  if (beam_bottom_at_cruise < hurdle_height_ + hurdle_margin_) {
    RCLCPP_WARN(get_logger(), "beam bottom at cruise %.2f m is below hurdle %.2f m + margin %.2f m",
      beam_bottom_at_cruise, hurdle_height_, hurdle_margin_);
  }

  phase_start_ = now();
  enterPhase(Phase::WaitScene);
  last_tick_ = now();
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate_hz_),
    std::bind(&TransportNode::onTimer, this));
}

void TransportNode::declareParameters()
{
  declare_parameter<std::vector<std::string>>("uavs", {"uav_1", "uav_2"});
  declare_parameter<std::string>("frames.map", "map");
  declare_parameter<double>("rate", 20.0);

  declare_parameter<std::string>("topics.pose", "mavros/local_position/pose");
  declare_parameter<std::string>("topics.mode", "vehicle/mode");
  declare_parameter<std::string>("topics.armed", "vehicle/armed");
  declare_parameter<std::string>("topics.setpoint", "control/pose_setpoint");
  declare_parameter<std::string>("topics.path", "planning/path");
  declare_parameter<std::string>("topics.attach", "payload/attach");
  declare_parameter<std::string>("topics.detach", "payload/detach");
  declare_parameter<std::string>("topics.latch_state", "payload/latch_state");
  declare_parameter<std::string>("topics.eyelet_1", "/perception/payload/eyelet_1");
  declare_parameter<std::string>("topics.eyelet_2", "/perception/payload/eyelet_2");
  declare_parameter<std::string>("topics.pad_blue", "/perception/pad/blue");
  declare_parameter<std::string>("topics.pad_red", "/perception/pad/red");
  declare_parameter<std::string>("topics.prompt", "/mission/prompt");
  declare_parameter<std::string>("topics.ready", "/mission/ready");

  declare_parameter<std::string>("topics.phase", "/planning/phase");
  declare_parameter<std::string>("topics.formation_error", "/planning/formation_error");

  declare_parameter<std::string>("services.guided", "control/guided");
  declare_parameter<std::string>("services.arm", "control/arm");
  declare_parameter<std::string>("services.takeoff", "control/takeoff");
  declare_parameter<std::string>("services.land", "control/land");
  declare_parameter<double>("services.request_period", 1.0);

  declare_parameter<bool>("start.require_ready", true);
  declare_parameter<int>("start.scene_samples", 10);
  declare_parameter<double>("takeoff.height", 0.85);
  declare_parameter<double>("takeoff.airborne_margin", 0.2);
  declare_parameter<double>("takeoff.tolerance", 0.05);
  declare_parameter<double>("takeoff.settle_time", 1.0);

  declare_parameter<double>("formation.length", 0.9);
  declare_parameter<double>("formation.coupling_gain", 4.0);
  declare_parameter<double>("formation.abort_error", 0.5);

  declare_parameter<double>("payload.tether_length", 0.45);
  declare_parameter<double>("payload.pivot_height", 0.053);
  declare_parameter<double>("payload.hook_offset", 0.025);

  declare_parameter<double>("plan.approach_height", 0.72);
  declare_parameter<double>("plan.latch_height", 0.495);
  declare_parameter<double>("plan.cruise_height", 0.9);
  declare_parameter<double>("plan.place_height", 0.495);
  declare_parameter<double>("plan.retreat_height", 0.68);
  declare_parameter<double>("plan.hurdle_height", 0.25);
  declare_parameter<double>("plan.hurdle_margin", 0.1);
  declare_parameter<double>("plan.duration.approach", 2.0);
  declare_parameter<double>("plan.duration.descend", 1.6);
  declare_parameter<double>("plan.duration.lift", 2.2);
  declare_parameter<double>("plan.duration.transport", 5.5);
  declare_parameter<double>("plan.duration.replan", 4.0);
  declare_parameter<double>("plan.duration.place", 2.4);
  declare_parameter<double>("plan.duration.retreat", 3.0);

  declare_parameter<double>("latch.capture_radius", 0.1);
  declare_parameter<double>("latch.capture_height", 0.01);
  declare_parameter<double>("latch.settle_time", 1.0);
  declare_parameter<double>("latch.hold_time", 1.0);
  declare_parameter<double>("latch.timeout", 20.0);
  declare_parameter<std::string>("latch.attached_state", "attached");

  declare_parameter<double>("place.yaw_deg", 0.0);
  declare_parameter<double>("place.tolerance", 0.06);
  declare_parameter<double>("place.settle_time", 0.8);
  declare_parameter<double>("place.timeout", 15.0);
  declare_parameter<double>("release.hold_time", 1.5);
  declare_parameter<double>("retreat.distance", 0.8);

  map_frame_ = get_parameter("frames.map").as_string();
  rate_hz_ = get_parameter("rate").as_double();
  request_period_ = get_parameter("services.request_period").as_double();
  scene_samples_ = static_cast<int>(get_parameter("start.scene_samples").as_int());
  takeoff_height_ = get_parameter("takeoff.height").as_double();
  airborne_margin_ = get_parameter("takeoff.airborne_margin").as_double();
  hover_settle_ = get_parameter("takeoff.settle_time").as_double();
  takeoff_tolerance_ = get_parameter("takeoff.tolerance").as_double();
  formation_length_ = get_parameter("formation.length").as_double();
  coupling_gain_ = get_parameter("formation.coupling_gain").as_double();
  abort_error_ = get_parameter("formation.abort_error").as_double();
  tether_length_ = get_parameter("payload.tether_length").as_double();
  pivot_height_ = get_parameter("payload.pivot_height").as_double();
  hook_offset_ = get_parameter("payload.hook_offset").as_double();
  approach_height_ = get_parameter("plan.approach_height").as_double();
  cruise_height_ = get_parameter("plan.cruise_height").as_double();
  latch_height_ = get_parameter("plan.latch_height").as_double();
  place_height_ = get_parameter("plan.place_height").as_double();
  retreat_height_ = get_parameter("plan.retreat_height").as_double();
  hurdle_height_ = get_parameter("plan.hurdle_height").as_double();
  hurdle_margin_ = get_parameter("plan.hurdle_margin").as_double();
  duration_approach_ = get_parameter("plan.duration.approach").as_double();
  duration_descend_ = get_parameter("plan.duration.descend").as_double();
  duration_lift_ = get_parameter("plan.duration.lift").as_double();
  duration_transport_ = get_parameter("plan.duration.transport").as_double();
  duration_replan_ = get_parameter("plan.duration.replan").as_double();
  duration_place_ = get_parameter("plan.duration.place").as_double();
  duration_retreat_ = get_parameter("plan.duration.retreat").as_double();
  capture_radius_ = get_parameter("latch.capture_radius").as_double();
  capture_height_ = get_parameter("latch.capture_height").as_double();
  capture_settle_ = get_parameter("latch.settle_time").as_double();
  latch_hold_ = get_parameter("latch.hold_time").as_double();
  latch_timeout_ = get_parameter("latch.timeout").as_double();
  attached_state_ = get_parameter("latch.attached_state").as_string();
  place_yaw_ = get_parameter("place.yaw_deg").as_double() * M_PI / 180.0;
  place_tolerance_ = get_parameter("place.tolerance").as_double();
  place_settle_ = get_parameter("place.settle_time").as_double();
  place_timeout_ = get_parameter("place.timeout").as_double();
  release_hold_ = get_parameter("release.hold_time").as_double();
  retreat_distance_ = get_parameter("retreat.distance").as_double();
}

void TransportNode::setupUav(Uav & uav, size_t index)
{
  const std::string ns = "/" + uav.name + "/";
  const double half = 0.5 * formation_length_;
  uav.formation_offset = Eigen::Vector3d(0.0, index == 0 ? -half : half, 0.0);

  uav.pose_sub = create_subscription<geometry_msgs::msg::PoseStamped>(
    ns + get_parameter("topics.pose").as_string(), rclcpp::SensorDataQoS(),
    [this, &uav](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
      try {
        const auto tf = tf_buffer_->lookupTransform(map_frame_, msg->header.frame_id, tf2::TimePointZero);
        geometry_msgs::msg::PoseStamped in_map;
        tf2::doTransform(*msg, in_map, tf);
        uav.position_map = Eigen::Vector3d(
          in_map.pose.position.x, in_map.pose.position.y, in_map.pose.position.z);
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s: %s", uav.name.c_str(), ex.what());
      }
    });
  const auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
  uav.mode_sub = create_subscription<std_msgs::msg::String>(
    ns + get_parameter("topics.mode").as_string(), latched_qos,
    [&uav](std_msgs::msg::String::ConstSharedPtr msg) {uav.mode = msg->data;});
  uav.armed_sub = create_subscription<std_msgs::msg::Bool>(
    ns + get_parameter("topics.armed").as_string(), latched_qos,
    [&uav](std_msgs::msg::Bool::ConstSharedPtr msg) {uav.armed = msg->data;});
  uav.latch_state_sub = create_subscription<std_msgs::msg::String>(
    ns + get_parameter("topics.latch_state").as_string(), 10,
    [this, &uav](std_msgs::msg::String::ConstSharedPtr msg) {uav.latched = msg->data == attached_state_;});

  uav.setpoint_pub = create_publisher<geometry_msgs::msg::PoseStamped>(
    ns + get_parameter("topics.setpoint").as_string(), 10);
  uav.path_pub = create_publisher<nav_msgs::msg::Path>(
    ns + get_parameter("topics.path").as_string(), latched_qos);
  uav.attach_pub = create_publisher<std_msgs::msg::Empty>(
    ns + get_parameter("topics.attach").as_string(), 10);
  uav.detach_pub = create_publisher<std_msgs::msg::Empty>(
    ns + get_parameter("topics.detach").as_string(), 10);

  uav.guided_client = create_client<std_srvs::srv::Trigger>(
    ns + get_parameter("services.guided").as_string());
  uav.arm_client = create_client<std_srvs::srv::Trigger>(
    ns + get_parameter("services.arm").as_string());
  uav.land_client = create_client<std_srvs::srv::Trigger>(
    ns + get_parameter("services.land").as_string());
  uav.takeoff_client = create_client<mikasa_interfaces::srv::Takeoff>(
    ns + get_parameter("services.takeoff").as_string());
  uav.last_request = now();
}

void TransportNode::onTimer()
{
  const rclcpp::Time tick = now();
  dt_ = std::clamp((tick - last_tick_).seconds(), 0.0, 5.0 / rate_hz_);
  last_tick_ = tick;

  switch (phase_) {
    case Phase::WaitScene: stepWaitScene(); break;
    case Phase::Takeoff: stepTakeoff(); break;
    case Phase::Approach: stepApproach(); break;
    case Phase::Descend: stepDescend(); break;
    case Phase::Latch: stepLatch(); break;
    case Phase::Lift: stepLift(); break;
    case Phase::Transport: stepTransport(); break;
    case Phase::Place: stepPlace(); break;
    case Phase::Release: stepRelease(); break;
    case Phase::Retreat: stepRetreat(); break;
    case Phase::Land: stepLand(); break;
    case Phase::Done: return;
    case Phase::Hold: break;
  }

  if ((phase_ >= Phase::Approach && phase_ <= Phase::Retreat) || phase_ == Phase::Hold) {
    publishSetpoints();
  }

  if (bothPositionsKnown()) {
    std_msgs::msg::Float64 err;
    err.data = formationError();
    formation_error_pub_->publish(err);
  }
}

void TransportNode::stepWaitScene()
{
  const bool scene_seen =
    static_cast<int>(eyelet_1_.samples.size()) >= scene_samples_ &&
    static_cast<int>(eyelet_2_.samples.size()) >= scene_samples_ &&
    pad_blue_.median().has_value() && pad_red_.median().has_value();

  if (!scene_ready_ || !scene_seen || !bothPositionsKnown()) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
      "waiting: ready=%d eyelets=%zu/%zu pads=%d/%d poses=%d", scene_ready_,
      eyelet_1_.samples.size(), eyelet_2_.samples.size(),
      pad_blue_.median().has_value(), pad_red_.median().has_value(), bothPositionsKnown());
    return;
  }
  enterPhase(Phase::Takeoff);
}

void TransportNode::stepTakeoff()
{
  bool all_airborne = true;
  for (auto & uav : uavs_) {
    const bool airborne = uav.position_map && (*uav.position_map).z() > takeoff_height_ - airborne_margin_;
    all_airborne = all_airborne && airborne;
    if (airborne) {
      continue;
    }
    if (!uav.position_map || !requestDue(uav)) {
      continue;
    }
    if (uav.mode != "GUIDED") {
      uav.guided_client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    } else if (!uav.armed) {
      uav.arm_client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    } else {
      auto req = std::make_shared<mikasa_interfaces::srv::Takeoff::Request>();
      req->height = takeoff_height_ - (*uav.position_map).z();
      uav.takeoff_client->async_send_request(req);
    }
  }

  // the takeoff of ArduPilot ends a bit low, the setpoints bring the drones to the exact hover
  if (all_airborne && !hovering_) {
    const Eigen::Vector3d p1 = *uavs_[0].position_map;
    const Eigen::Vector3d p2 = *uavs_[1].position_map;
    const Eigen::Vector3d d = p2 - p1;
    reference_.center = 0.5 * (p1 + p2);
    reference_.center.z() = takeoff_height_;
    reference_.yaw = std::atan2(-d.x(), d.y());
    reference_rate_ = FormationRate();
    hovering_ = true;
  }
  if (!hovering_) {
    return;
  }
  publishSetpoints();
  for (const auto & uav : uavs_) {
    if ((*uav.position_map - slotPosition(uav, reference_)).norm() > takeoff_tolerance_) {
      settled_since_.reset();
      return;
    }
  }
  if (!settled_since_) {
    settled_since_ = now();
  }
  if ((now() - *settled_since_).seconds() >= hover_settle_) {
    enterPhase(Phase::Approach);
  }
}

void TransportNode::stepApproach()
{
  if (advanceSegment(dt_)) {
    enterPhase(Phase::Descend);
  }
}

void TransportNode::stepDescend()
{
  if (advanceSegment(dt_)) {
    enterPhase(Phase::Latch);
  }
}

void TransportNode::stepLatch()
{
  // the latch is rigid, closed any higher it would make the tether longer
  const double meet_height = pivot_height_ + tether_length_ + hook_offset_;
  const std::array<Eigen::Vector3d, 2> eyelets{*eyelet_1_frozen_, *eyelet_2_frozen_};

  for (size_t i = 0; i < 2; ++i) {
    Uav & uav = uavs_[i];
    if (uav.latched || !uav.position_map) {
      continue;
    }
    Eigen::Vector3d target = eyelets[i];
    target.z() = meet_height;
    const double dist = (*uav.position_map - target).norm();
    if (dist > capture_radius_ || (*uav.position_map).z() > meet_height + capture_height_) {
      uav.in_capture_since.reset();
      continue;
    }
    if (!uav.in_capture_since) {
      uav.in_capture_since = now();
    }
    if ((now() - *uav.in_capture_since).seconds() >= capture_settle_) {
      uav.attach_pub->publish(std_msgs::msg::Empty());
      uav.grasp_offset = *uav.position_map - target;
      uav.grasp_offset.z() = 0.0;
      RCLCPP_INFO(get_logger(), "%s latching (%.3f m from hook)", uav.name.c_str(), dist);
    }
  }

  if (everyoneLatched()) {
    if (!all_latched_since_) {
      all_latched_since_ = now();
    }
    if ((now() - *all_latched_since_).seconds() > latch_hold_) {
      enterPhase(Phase::Lift);
    }
    return;
  }
  if (elapsedInPhase() > latch_timeout_) {
    RCLCPP_ERROR(get_logger(), "latch timeout");
    enterPhase(Phase::Hold);
  }
}

void TransportNode::stepLift()
{
  if (formationError() > abort_error_) {
    RCLCPP_ERROR(get_logger(), "formation error %.2f m during lift", formationError());
    enterPhase(Phase::Hold);
    return;
  }
  if (advanceSegment(dt_)) {
    enterPhase(Phase::Transport);
  }
}

void TransportNode::stepTransport()
{
  if (formationError() > abort_error_) {
    RCLCPP_ERROR(get_logger(), "formation error %.2f m during transport", formationError());
    enterPhase(Phase::Hold);
    return;
  }
  if (replan_requested_) {
    replan_requested_ = false;
    startSegment(padGoal(cruise_height_), duration_replan_);
    RCLCPP_INFO(get_logger(), "replanned transport to %s pad", target_pad_.c_str());
  }
  if (advanceSegment(dt_)) {
    enterPhase(Phase::Place);
  }
}

void TransportNode::stepPlace()
{
  if (!advanceSegment(dt_)) {
    return;
  }
  if (trackingError() > place_tolerance_) {
    settled_since_.reset();
  } else if (!settled_since_) {
    settled_since_ = now();
  }
  const bool settled = settled_since_ && (now() - *settled_since_).seconds() >= place_settle_;
  if (settled) {
    enterPhase(Phase::Release);
  } else if (elapsedInPhase() > duration_place_ + place_timeout_) {
    RCLCPP_ERROR(get_logger(), "did not settle over the pad, tracking error %.2f m", trackingError());
    enterPhase(Phase::Hold);
  }
}

void TransportNode::stepRelease()
{
  if (!everyoneReleased()) {
    for (auto & uav : uavs_) {
      if (uav.latched) {
        uav.detach_pub->publish(std_msgs::msg::Empty());
      }
    }
    return;
  }
  if (!released_since_) {
    released_since_ = now();
  }
  if ((now() - *released_since_).seconds() > release_hold_) {
    enterPhase(Phase::Retreat);
  }
}

void TransportNode::stepRetreat()
{
  if (advanceSegment(dt_)) {
    enterPhase(Phase::Land);
  }
}

void TransportNode::stepLand()
{
  bool all_disarmed = true;
  for (auto & uav : uavs_) {
    all_disarmed = all_disarmed && !uav.armed;
    if (uav.mode != "LAND" && requestDue(uav)) {
      uav.land_client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    }
  }
  if (all_disarmed) {
    enterPhase(Phase::Done);
  }
}

void TransportNode::enterPhase(Phase phase)
{
  phase_ = phase;
  phase_start_ = now();
  RCLCPP_INFO(get_logger(), "phase -> %s", phaseName(phase).c_str());

  std_msgs::msg::String msg;
  msg.data = phaseName(phase);
  phase_pub_->publish(msg);

  switch (phase) {
    case Phase::Approach: {
      const Eigen::Vector3d mid = 0.5 * (*eyelet_1_.median() + *eyelet_2_.median());
      FormationPose goal;
      goal.center = Eigen::Vector3d(mid.x(), mid.y(), approach_height_);
      goal.yaw = formationYawFromEyelets();
      startSegment(goal, duration_approach_);
      break;
    }
    case Phase::Descend: {
      eyelet_1_frozen_ = eyelet_1_.median();
      eyelet_2_frozen_ = eyelet_2_.median();
      // the drones hide the pads later on, and the pads do not move
      pad_blue_frozen_ = pad_blue_.median();
      pad_red_frozen_ = pad_red_.median();
      const Eigen::Vector3d mid = 0.5 * (*eyelet_1_frozen_ + *eyelet_2_frozen_);
      FormationPose goal;
      goal.center = Eigen::Vector3d(mid.x(), mid.y(), latch_height_);
      goal.yaw = formationYawFromEyelets();
      startSegment(goal, duration_descend_);
      break;
    }
    case Phase::Lift: {
      FormationPose goal = reference_;
      goal.center.z() = cruise_height_;
      startSegment(goal, duration_lift_);
      break;
    }
    case Phase::Transport:
      replan_requested_ = false;
      startSegment(padGoal(cruise_height_), duration_transport_);
      break;
    case Phase::Place:
      settled_since_.reset();
      startSegment(padGoal(place_height_), duration_place_);
      break;
    case Phase::Release:
      released_since_.reset();
      break;
    case Phase::Retreat: {
      FormationPose goal = reference_;
      goal.center.z() = retreat_height_;
      // land past the beam, not on it
      goal.center += retreat_distance_ * Eigen::Vector3d(std::cos(goal.yaw), std::sin(goal.yaw), 0.0);
      startSegment(goal, duration_retreat_);
      break;
    }
    case Phase::Hold:
      reference_rate_ = FormationRate();
      break;
    default:
      break;
  }
}

void TransportNode::startSegment(const FormationPose & goal, double duration)
{
  segment_ = FormationSegment(reference_, reference_rate_, goal, duration);
  segment_time_ = 0.0;
  publishPaths();
}

bool TransportNode::advanceSegment(double dt)
{
  const double error = bothPositionsKnown() ? formationError() : 0.0;
  segment_time_ += dt / (1.0 + coupling_gain_ * error);
  reference_ = segment_.pose(segment_time_);
  reference_rate_ = segment_.rate(segment_time_);
  return segment_time_ >= segment_.duration();
}

void TransportNode::publishSetpoints()
{
  for (auto & uav : uavs_) {
    const Eigen::Vector3d p = slotPosition(uav, reference_);
    geometry_msgs::msg::PoseStamped in_map;
    in_map.header.frame_id = map_frame_;
    in_map.header.stamp = now();
    in_map.pose.position.x = p.x();
    in_map.pose.position.y = p.y();
    in_map.pose.position.z = p.z();
    in_map.pose.orientation.w = 1.0;
    uav.setpoint_pub->publish(in_map);
  }
}

void TransportNode::publishPaths()
{
  const int points = 40;
  for (auto & uav : uavs_) {
    nav_msgs::msg::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = now();
    for (int i = 0; i <= points; ++i) {
      const Eigen::Vector3d p = slotPosition(uav, segment_.pose(segment_.duration() * i / points));
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = p.x();
      pose.pose.position.y = p.y();
      pose.pose.position.z = p.z();
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }
    uav.path_pub->publish(path);
  }
}

bool TransportNode::requestDue(Uav & uav)
{
  if ((now() - uav.last_request).seconds() < request_period_) {
    return false;
  }
  uav.last_request = now();
  return true;
}

double TransportNode::formationError() const
{
  if (!bothPositionsKnown()) {
    return 0.0;
  }
  const Eigen::Vector3d measured = *uavs_[1].position_map - *uavs_[0].position_map;
  const Eigen::Vector3d desired =
    Eigen::AngleAxisd(reference_.yaw, Eigen::Vector3d::UnitZ()) *
    (uavs_[1].formation_offset - uavs_[0].formation_offset);
  return (measured - desired).norm();
}

double TransportNode::trackingError() const
{
  if (!bothPositionsKnown()) {
    return std::numeric_limits<double>::infinity();
  }
  const Eigen::Vector3d center = 0.5 * (*uavs_[0].position_map + *uavs_[1].position_map);
  return (center - reference_.center).head<2>().norm();
}

double TransportNode::formationYawFromEyelets() const
{
  const auto e1 = eyelet_1_frozen_ ? eyelet_1_frozen_ : eyelet_1_.median();
  const auto e2 = eyelet_2_frozen_ ? eyelet_2_frozen_ : eyelet_2_.median();
  const Eigen::Vector3d d = *e2 - *e1;
  return std::atan2(-d.x(), d.y());
}

Eigen::Vector3d TransportNode::slotPosition(const Uav & uav, const FormationPose & pose) const
{
  return pose.center + Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()) * uav.formation_offset;
}

FormationPose TransportNode::padGoal(double height) const
{
  const Eigen::Vector3d pad = target_pad_ == "red" ? *pad_red_frozen_ : *pad_blue_frozen_;
  FormationPose goal;
  const Eigen::Vector3d grasp = 0.5 * (uavs_[0].grasp_offset + uavs_[1].grasp_offset);
  goal.center = Eigen::Vector3d(pad.x() + grasp.x(), pad.y() + grasp.y(), height);
  goal.yaw = place_yaw_;
  return goal;
}

bool TransportNode::bothPositionsKnown() const
{
  return uavs_[0].position_map.has_value() && uavs_[1].position_map.has_value();
}

bool TransportNode::everyoneLatched() const
{
  return uavs_[0].latched && uavs_[1].latched;
}

bool TransportNode::everyoneReleased() const
{
  return !uavs_[0].latched && !uavs_[1].latched;
}

double TransportNode::elapsedInPhase() const
{
  return (now() - phase_start_).seconds();
}

}  // namespace mikasa_transport
