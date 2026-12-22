#include "mikasa_viz/drone_markers.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mikasa_viz::DroneMarkers>());
  rclcpp::shutdown();
  return 0;
}
