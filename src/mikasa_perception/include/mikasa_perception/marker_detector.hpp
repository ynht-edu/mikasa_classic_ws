#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

namespace mikasa_perception
{

struct HsvRange
{
  cv::Scalar lower;
  cv::Scalar upper;
};

struct Target
{
  std::string name;
  std::vector<HsvRange> ranges;
  double plane_height{0.0};
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub;
};

class MarkerDetector : public rclcpp::Node
{
public:
  explicit MarkerDetector(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onCameraInfo(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
  void onImage(sensor_msgs::msg::Image::ConstSharedPtr msg);
  void onPhase(std_msgs::msg::String::ConstSharedPtr msg);

  std::vector<HsvRange> readRanges(const std::string & color);
  std::optional<cv::Point2d> centroid(const cv::Mat & hsv, const Target & target, cv::Mat & mask) const;
  std::optional<Eigen::Vector3d> projectToPlane(const cv::Point2d & pixel, double plane_height) const;
  void drawDetection(
    cv::Mat & image, const std::string & name, const cv::Point2d & pixel, const cv::Mat & mask) const;
  void drawStatus(cv::Mat & image) const;

  std::vector<Target> targets_;
  std::string map_frame_;
  int min_pixels_{20};
  int blur_size_{3};
  bool publish_debug_{false};
  int debug_scale_{1};
  std::string phase_;
  std::string lock_phase_;
  std::map<std::string, cv::Point2d> last_pixels_;
  std::map<std::string, cv::Point2d> locked_pixels_;

  Eigen::Vector3d camera_position_;
  Eigen::Matrix3d map_from_optical_;
  std::optional<Eigen::Matrix3d> k_inverse_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr phase_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};

}  // namespace mikasa_perception
