#include "mikasa_perception/marker_detector.hpp"

#include <algorithm>

#include <cv_bridge/cv_bridge.hpp>

#include <opencv2/imgproc.hpp>

namespace mikasa_perception
{

namespace
{

void drawText(cv::Mat & image, const std::string & text, const cv::Point & at, const cv::Scalar & color)
{
  cv::putText(image, text, at, cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
  cv::putText(image, text, at, cv::FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv::LINE_AA);
}

}  // namespace

MarkerDetector::MarkerDetector(const rclcpp::NodeOptions & options)
: Node("marker_detector", options)
{
  declare_parameter<std::string>("topics.image", "/sensing/overhead/image_raw");
  declare_parameter<std::string>("topics.camera_info", "/sensing/overhead/camera_info");
  declare_parameter<std::string>("topics.debug_image", "/perception/debug_image");
  declare_parameter<std::string>("topics.phase", "/planning/phase");
  declare_parameter<std::string>("frames.map", "map");
  declare_parameter<std::vector<double>>("camera.position", {0.0, -3.2, 3.6});
  declare_parameter<std::vector<double>>("camera.rpy", {0.0, 0.85, 1.5708});
  declare_parameter<int>("detection.min_pixels", 20);
  declare_parameter<int>("detection.blur", 3);
  declare_parameter<bool>("debug.publish", false);
  declare_parameter<int>("debug.scale", 1);
  declare_parameter<std::string>("debug.lock_phase", "descend");
  declare_parameter<std::vector<std::string>>("targets", {"eyelet_1", "eyelet_2", "pad_blue", "pad_red"});

  map_frame_ = get_parameter("frames.map").as_string();
  min_pixels_ = static_cast<int>(get_parameter("detection.min_pixels").as_int());
  blur_size_ = static_cast<int>(get_parameter("detection.blur").as_int());
  publish_debug_ = get_parameter("debug.publish").as_bool();
  debug_scale_ = std::max<int>(1, get_parameter("debug.scale").as_int());

  const auto pos = get_parameter("camera.position").as_double_array();
  const auto rpy = get_parameter("camera.rpy").as_double_array();
  if (pos.size() != 3 || rpy.size() != 3) {
    throw std::runtime_error("camera.position and camera.rpy need 3 values");
  }
  camera_position_ = Eigen::Vector3d(pos[0], pos[1], pos[2]);
  const Eigen::Matrix3d map_from_link =
    (Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX())).toRotationMatrix();
  Eigen::Matrix3d link_from_optical;
  link_from_optical << 0.0, 0.0, 1.0,
    -1.0, 0.0, 0.0,
    0.0, -1.0, 0.0;
  map_from_optical_ = map_from_link * link_from_optical;

  const auto target_names = get_parameter("targets").as_string_array();
  for (const auto & name : target_names) {
    declare_parameter<std::string>(name + ".color", "");
    declare_parameter<double>(name + ".plane_height", 0.0);
    declare_parameter<std::string>(name + ".topic", "/perception/" + name);

    Target target;
    target.name = name;
    target.ranges = readRanges(get_parameter(name + ".color").as_string());
    target.plane_height = get_parameter(name + ".plane_height").as_double();
    target.pub = create_publisher<geometry_msgs::msg::PointStamped>(
      get_parameter(name + ".topic").as_string(), rclcpp::SensorDataQoS());
    targets_.push_back(target);
  }

  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    get_parameter("topics.camera_info").as_string(), rclcpp::SensorDataQoS(),
    std::bind(&MarkerDetector::onCameraInfo, this, std::placeholders::_1));
  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    get_parameter("topics.image").as_string(), rclcpp::SensorDataQoS(),
    std::bind(&MarkerDetector::onImage, this, std::placeholders::_1));
  if (publish_debug_) {
    lock_phase_ = get_parameter("debug.lock_phase").as_string();
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>(get_parameter("topics.debug_image").as_string(), 1);
    phase_sub_ = create_subscription<std_msgs::msg::String>(
      get_parameter("topics.phase").as_string(), rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&MarkerDetector::onPhase, this, std::placeholders::_1));
  }
}

std::vector<HsvRange> MarkerDetector::readRanges(const std::string & color)
{
  if (color.empty()) {
    throw std::runtime_error("every target needs a color");
  }
  const std::string key = "hsv." + color;
  if (!has_parameter(key)) {
    declare_parameter<std::vector<int64_t>>(key, std::vector<int64_t>{});
  }
  const auto flat = get_parameter(key).as_integer_array();
  if (flat.empty() || flat.size() % 6 != 0) {
    throw std::runtime_error(key + " must hold one or more [h_lo, s_lo, v_lo, h_hi, s_hi, v_hi] groups");
  }
  std::vector<HsvRange> ranges;
  for (size_t i = 0; i < flat.size(); i += 6) {
    ranges.push_back({
        cv::Scalar(flat[i], flat[i + 1], flat[i + 2]),
        cv::Scalar(flat[i + 3], flat[i + 4], flat[i + 5])});
  }
  return ranges;
}

void MarkerDetector::onCameraInfo(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
{
  Eigen::Matrix3d k;
  k << msg->k[0], msg->k[1], msg->k[2],
    msg->k[3], msg->k[4], msg->k[5],
    msg->k[6], msg->k[7], msg->k[8];
  if (std::abs(k.determinant()) > 1e-9) {
    k_inverse_ = k.inverse();
  }
}

void MarkerDetector::onPhase(std_msgs::msg::String::ConstSharedPtr msg)
{
  phase_ = msg->data;
  if (phase_ == lock_phase_) {
    locked_pixels_ = last_pixels_;
  }
}

void MarkerDetector::onImage(sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  if (!k_inverse_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for camera_info");
    return;
  }

  cv_bridge::CvImageConstPtr rgb;
  try {
    rgb = cv_bridge::toCvShare(msg, "rgb8");
  } catch (const cv_bridge::Exception & ex) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge: %s", ex.what());
    return;
  }

  cv::Mat filtered;
  cv::medianBlur(rgb->image, filtered, blur_size_);
  cv::Mat hsv;
  cv::cvtColor(filtered, hsv, cv::COLOR_RGB2HSV);

  cv::Mat debug;
  if (publish_debug_) {
    // drawn on an enlarged copy, the camera image is too small for the labels
    cv::resize(rgb->image, debug, cv::Size(), debug_scale_, debug_scale_, cv::INTER_CUBIC);
    last_pixels_.clear();
  }

  for (const auto & target : targets_) {
    cv::Mat mask;
    const auto pixel = centroid(hsv, target, mask);
    if (!pixel) {
      continue;
    }
    const auto point = projectToPlane(*pixel, target.plane_height);
    if (!point) {
      continue;
    }

    geometry_msgs::msg::PointStamped out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = map_frame_;
    out.point.x = point->x();
    out.point.y = point->y();
    out.point.z = point->z();
    target.pub->publish(out);

    if (publish_debug_) {
      last_pixels_[target.name] = *pixel * debug_scale_;
      cv::Mat large_mask;
      cv::resize(mask, large_mask, debug.size(), 0, 0, cv::INTER_NEAREST);
      drawDetection(debug, target.name, last_pixels_[target.name], large_mask);
    }
  }

  if (publish_debug_) {
    drawStatus(debug);
    debug_pub_->publish(*cv_bridge::CvImage(msg->header, "rgb8", debug).toImageMsg());
  }
}

void MarkerDetector::drawDetection(
  cv::Mat & image, const std::string & name, const cv::Point2d & pixel, const cv::Mat & mask) const
{
  const cv::Scalar yellow(255, 230, 0);
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  cv::drawContours(image, contours, -1, yellow, 2, cv::LINE_AA);
  cv::drawMarker(image, pixel, yellow, cv::MARKER_CROSS, 12, 1, cv::LINE_AA);
  drawText(image, name, cv::Point(pixel) + cv::Point(14, -12), yellow);
}

void MarkerDetector::drawStatus(cv::Mat & image) const
{
  const cv::Scalar white(255, 255, 255);
  const cv::Scalar cyan(0, 255, 255);
  const cv::Scalar gray(190, 190, 190);
  for (const auto & [name, pixel] : locked_pixels_) {
    cv::circle(image, pixel, 14, cyan, 2, cv::LINE_AA);
  }
  drawText(image, "phase: " + phase_, {10, 20}, white);
  drawText(image, "yellow: live detection", {10, 40}, cv::Scalar(255, 230, 0));
  if (!locked_pixels_.empty()) {
    drawText(image, "cyan: locked, used by the planner", {10, 60}, cyan);
  }
  int y = 20;
  for (const auto & target : targets_) {
    const bool seen = last_pixels_.count(target.name) > 0;
    drawText(image, target.name + (seen ? ": seen" : ": not seen"), {image.cols - 160, y}, seen ? white : gray);
    y += 20;
  }
}

std::optional<cv::Point2d> MarkerDetector::centroid(
  const cv::Mat & hsv, const Target & target, cv::Mat & mask) const
{
  mask = cv::Mat::zeros(hsv.size(), CV_8UC1);
  for (const auto & range : target.ranges) {
    cv::Mat part;
    cv::inRange(hsv, range.lower, range.upper, part);
    cv::bitwise_or(mask, part, mask);
  }
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::Mat::ones(3, 3, CV_8U));

  // the iris propellers are green and blue too, only the largest blob is the target
  cv::Mat labels, stats, centers;
  const int count = cv::connectedComponentsWithStats(mask, labels, stats, centers);
  int best = 0;
  for (int i = 1; i < count; ++i) {
    if (best == 0 || stats.at<int>(i, cv::CC_STAT_AREA) > stats.at<int>(best, cv::CC_STAT_AREA)) {
      best = i;
    }
  }
  if (best == 0 || stats.at<int>(best, cv::CC_STAT_AREA) < min_pixels_) {
    return std::nullopt;
  }
  mask = labels == best;
  // pixel (0, 0) covers 0..1 in the camera model, its centre is at 0.5
  return cv::Point2d(centers.at<double>(best, 0) + 0.5, centers.at<double>(best, 1) + 0.5);
}

std::optional<Eigen::Vector3d> MarkerDetector::projectToPlane(
  const cv::Point2d & pixel, double plane_height) const
{
  const Eigen::Vector3d ray_optical = *k_inverse_ * Eigen::Vector3d(pixel.x, pixel.y, 1.0);
  const Eigen::Vector3d ray_map = map_from_optical_ * ray_optical;
  if (std::abs(ray_map.z()) < 1e-6) {
    return std::nullopt;
  }
  const double s = (plane_height - camera_position_.z()) / ray_map.z();
  if (s <= 0.0) {
    return std::nullopt;
  }
  return camera_position_ + s * ray_map;
}

}  // namespace mikasa_perception
