
#include <rclcpp_utils/converts.hpp>

using namespace std;
namespace rclcpp_utils {
namespace converts {

/**
 * @brief Yaw回転角度をQuaternionへ変換
 *
 * @param yaw Yaw回転角度
 * @return geometry_msgs::msg::Quaternion
 */
geometry_msgs::msg::Quaternion ToQuaternion(const double& yaw) {
  tf2::Quaternion tf_q;
  tf_q.setRPY(0, 0, yaw);
  return tf2::toMsg(tf_q);
}

/**
 * @brief Yaw回転角度の加算
 *
 * @param q　入力Quaternion
 * @param add_yaw　加算するYaw回転角度
 * @return geometry_msgs::msg::Quaternion　加算後のQuaternion
 */
geometry_msgs::msg::Quaternion AddYawToQuaternion(const geometry_msgs::msg::Quaternion& q, const double& add_yaw) {
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  tf2::Matrix3x3 m(tf_q);
  double r, p, y;
  m.getRPY(r, p, y);
  // add yaw
  tf_q.setRPY(r, p, y + add_yaw);
  return tf2::toMsg(tf_q);
}

/**
 * @brief QuaternionからYaw回転角度のみに変換
 *
 * @param q 入力Quaternion
 * @return double　yaw角度
 */
double ToYaw(const geometry_msgs::msg::Quaternion& q) {
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  tf2::Matrix3x3 m(tf_q);
  double r, p, y;
  m.getRPY(r, p, y);
  return y;
}

/**
 * @brief std::Map型をKeyVal request srvに変換する関数
 *
 * @param src
 * @return common_srvs::srv::KeyValSrv::Request
 */
common_srvs::srv::KeyValSrv::Request ToKeyValRequest(const std::map<std::string, std::string>& src) {
  common_srvs::srv::KeyValSrv::Request srv;
  auto itr = src.begin();
  for (; itr != src.end(); itr++) {
    srv.data.keys.push_back(itr->first);
    srv.data.vals.push_back(itr->second);
  }
  return srv;
}

/**
 * @brief std::Map型をKeyVal respose srvに変換する関数
 *
 * @param src
 * @return common_srvs::srv::KeyValSrv::Response
 */
common_srvs::srv::KeyValSrv::Response ToKeyValResponse(const map<std::string, std::string>& src) {
  common_srvs::srv::KeyValSrv::Response srv;
  auto itr = src.begin();
  srv.data.keys.clear();
  srv.data.keys.clear();
  for (; itr != src.end(); itr++) {
    srv.data.keys.push_back(itr->first);
    srv.data.vals.push_back(itr->second);
  }
  return srv;
}

/**
 * @brief KeyVal srvをstd::Map型に変換する関数
 *
 * @param src
 * @return std::map<std::string, std::string>
 */
std::map<std::string, std::string> ToStdMap(const common_srvs::srv::KeyValSrv::Request::SharedPtr src) {
  std::map<std::string, std::string> map;
  if (src->data.keys.size() > src->data.vals.size()) return map;
  for (unsigned int i = 0; i < src->data.keys.size(); i++) {
    map[src->data.keys[i]] = src->data.vals[i];
  }
  // c++17からstd::moveが不要
  return map;
}

/**
 * @brief KeyVal srvをstd::Map型に変換する関数
 *
 * @param src
 * @return std::map<std::string, std::string>
 */
std::map<std::string, std::string> ToStdMap(const common_srvs::srv::KeyValSrv::Response::SharedPtr src) {
  std::map<std::string, std::string> map;
  if (src->data.keys.size() > src->data.vals.size()) return map;
  for (unsigned int i = 0; i < src->data.keys.size(); i++) {
    map[src->data.keys[i]] = src->data.vals[i];
  }
  // c++17からstd::moveが不要
  return map;
}

/**
 * @brief KeyVal msgをstd::Map型に変換する関数
 *
 * @param src
 * @return std::map<std::string, std::string>
 */
std::map<std::string, std::string> ToStdMap(const common_msgs::msg::KeyValMsg::SharedPtr src) {
  std::map<std::string, std::string> map;
  if (src->keys.size() > src->vals.size()) return map;
  for (unsigned int i = 0; i < src->keys.size(); i++) {
    map[src->keys[i]] = src->vals[i];
  }
  // c++17からstd::moveが不要
  return map;
}

/**
 * @brief Map型をstring型に変換する（Log出力用）
 *
 * @param src
 * @return std::string
 */
std::string ToLogMsg(const std::map<std::string, std::string>& src) {
  std::string msg;
  auto itr = src.begin();
  msg = "";
  for (; itr != src.end(); itr++) {
    msg += itr->first;
    msg += "{" + itr->second + "}, ";
  }
  return msg;
}

}  // namespace converts
}  // namespace rclcpp_utils