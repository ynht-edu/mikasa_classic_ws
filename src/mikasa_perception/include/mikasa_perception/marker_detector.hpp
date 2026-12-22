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

  std::vector<HsvRange> readRanges(const std::string & color);
  std::optional<cv::Point2d> centroid(const cv::Mat & hsv, const Target & target, cv::Mat & mask) const;
  std::optional<Eigen::Vector3d> projectToPlane(const cv::Point2d & pixel, double plane_height) const;

  std::vector<Target> targets_;
  std::string map_frame_;
  int min_pixels_{20};
  int blur_size_{3};
  bool publish_debug_{false};

  Eigen::Vector3d camera_position_;
  Eigen::Matrix3d map_from_optical_;
  std::optional<Eigen::Matrix3d> k_inverse_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};

}  // namespace mikasa_perception
