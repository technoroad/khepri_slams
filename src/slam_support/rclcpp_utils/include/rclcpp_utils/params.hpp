
#pragma once

#include <rcl_interfaces/msg/parameter_value.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rclcpp_utils {
namespace params {

std::string GetParam(const std::string& key, const std::string& def, const rclcpp::Node& n);

rcl_interfaces::msg::ParameterValue GetGlobalParam(rclcpp::Node::SharedPtr node,
                                                   const std::string& server_name,
                                                   const std::string& param_name);

}  // namespace params
}  // namespace rclcpp_utils
