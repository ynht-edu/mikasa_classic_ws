#include "mikasa_viz/setpoint_markers.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mikasa_viz::SetpointMarkers>());
  rclcpp::shutdown();
  return 0;
}
