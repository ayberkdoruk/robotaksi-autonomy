#include "mutex_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MutexNode>());
  rclcpp::shutdown();
  return 0;
}
