#include <rclcpp/rclcpp.hpp>

#include "mikasa_perception/marker_detector.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mikasa_perception::MarkerDetector>());
  rclcpp::shutdown();
  return 0;
}
