#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "hbot_web/web_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<hbot_web::WebNode>();
  if (!node->startServer()) {
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  node->stopAll();
  rclcpp::shutdown();
  return 0;
}
