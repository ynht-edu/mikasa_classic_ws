#include "mikasa_mavros/bridge.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mikasa_mavros::Bridge>());
  rclcpp::shutdown();
  return 0;
}
