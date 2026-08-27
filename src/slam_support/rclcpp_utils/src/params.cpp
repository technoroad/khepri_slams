#include <rclcpp_utils/params.hpp>

using namespace std;

namespace rclcpp_utils {
namespace params {

string GetParam(const string& key, const string& def, const rclcpp::Node* n)
{
  string val;
  if (n->get_parameter(key, val)) {
    RCLCPP_INFO(n->get_logger(), "%s: %s", key.c_str(), val.c_str());
  } else {
    RCLCPP_WARN(n->get_logger(), "Could not get param %s. Set default value: %s", key.c_str(),
                def.c_str());
  }
  val = def;
  return val;
}

rcl_interfaces::msg::ParameterValue GetGlobalParam(rclcpp::Node::SharedPtr node,
                                                   const string& server_name,
                                                   const string& param_name)
{
  rcl_interfaces::msg::ParameterValue ret;
  using namespace std::chrono_literals;

  auto cli =
      node->create_client<rcl_interfaces::srv::GetParameters>(server_name + "/get_parameters");

  try {
    cli->wait_for_service(1s);
    auto req = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    req->names.push_back(param_name);
    auto future = cli->async_send_request(req);
    if (rclcpp::spin_until_future_complete(node, future, 1s) == rclcpp::FutureReturnCode::SUCCESS) {
      auto res = future.get();
      ret = res->values[0];
    } else {
      RCLCPP_ERROR(node->get_logger(), "[%s] Didn't return request.", __func__);
    }
  } catch (std::exception& e) {
    RCLCPP_ERROR(node->get_logger(), "[%s] Maybe %s service not available.", __func__,
                 server_name.c_str());
  }
  return ret;
}

}  // namespace params
}  // namespace rclcpp_utils
