#include "mikasa_eval/transport_eval.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mikasa_eval::TransportEval>());
  rclcpp::shutdown();
  return 0;
}
