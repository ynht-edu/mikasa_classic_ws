#include <rclcpp/rclcpp.hpp>

#include "mikasa_viz/scene_markers.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mikasa_viz::SceneMarkers>());
  rclcpp::shutdown();
  return 0;
}
