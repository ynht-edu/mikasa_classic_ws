#include <rclcpp/rclcpp.hpp>

#include "mikasa_transport/scenario.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mikasa_transport::ScenarioNode>());
  rclcpp::shutdown();
  return 0;
}
