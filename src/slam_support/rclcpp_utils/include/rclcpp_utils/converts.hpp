#pragma once

#include <common_msgs/msg/key_val_msg.hpp>
#include <common_srvs/srv/key_val_srv.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace rclcpp_utils {
namespace converts {

geometry_msgs::msg::Quaternion ToQuaternion(const double& yaw);
geometry_msgs::msg::Quaternion AddYawToQuaternion(const geometry_msgs::msg::Quaternion& q, const double& add_yaw);
double ToYaw(const geometry_msgs::msg::Quaternion& q);

common_srvs::srv::KeyValSrv::Request ToKeyValRequest(const std::map<std::string, std::string>& src);
common_srvs::srv::KeyValSrv::Response ToKeyValResponse(const std::map<std::string, std::string>& src);

std::map<std::string, std::string> ToStdMap(const common_srvs::srv::KeyValSrv::Request::SharedPtr src);
std::map<std::string, std::string> ToStdMap(const common_srvs::srv::KeyValSrv::Response::SharedPtr src);
std::map<std::string, std::string> ToStdMap(const common_msgs::msg::KeyValMsg::SharedPtr src);

std::string ToLogMsg(const std::map<std::string, std::string>& src);

}  // namespace converts
}  // namespace rclcpp_utils