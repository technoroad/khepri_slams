#include <cstdio>

#include "khepri_driver/khepri_driver.hpp"

int main(int argc, char** argv) {
  (void)argc;
  (void)argv;

  rclcpp::init(argc, argv);

  auto node = std::make_shared<khepri_driver::khepriDriver>("khepri_driver_node");
  rclcpp::spin(node);
  rclcpp::shutdown();

  return 0;
}
