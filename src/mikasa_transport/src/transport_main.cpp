#include <rclcpp/rclcpp.hpp>

#include "mikasa_transport/transport.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mikasa_transport::TransportNode>());
  rclcpp::shutdown();
  return 0;
}
