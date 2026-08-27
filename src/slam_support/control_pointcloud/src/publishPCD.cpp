
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#define PCL_NO_PRECOMPILE
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

/**
 * PCDファイルを読み込み
 * 指定出力のフレームに変換後、出力するNode
 */
class PublishPCD : public rclcpp::Node {
 public:
  PublishPCD() : Node("publish_pcd_node") {
    origin_cloud_pub_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("origin_cloud", rclcpp::QoS(1).durability(rclcpp::DurabilityPolicy::TransientLocal));

    auto output_frame_id = this->declare_parameter<std::string>("output_frame_id", "map");
    auto transform_str_data = this->declare_parameter<std::string>("transform", "0.0, 0.0, 0.0, 0.0, 0.0, 0.0");
    RCLCPP_INFO(this->get_logger(), "transform data : %s", transform_str_data.c_str());

    std::vector<double> transform_data = parseArrayString(transform_str_data);
    auto v3 = Eigen::Vector3f();
    auto qt = Eigen::Quaternionf();
    if (transform_data.size() == 7) {
      v3 = Eigen::Vector3f(transform_data[0], transform_data[1], transform_data[2]);
      qt = Eigen::Quaternionf(transform_data[6], transform_data[3], transform_data[4], transform_data[5]);
    } else if (transform_data.size() == 6) {
      v3 = Eigen::Vector3f(transform_data[0], transform_data[1], transform_data[2]);
      tf2::Quaternion q;
      q.setRPY(transform_data[3], transform_data[4], transform_data[5]);
      qt = Eigen::Quaternionf(q.w(), q.x(), q.y(), q.z());
    } else {
      RCLCPP_ERROR(this->get_logger(), "transform data size is 6 or 7");
      rclcpp::shutdown();
      return;
    }

    std::string file_path = this->declare_parameter<std::string>("pcd_file_path");
    auto point_type = this->declare_parameter<std::string>("pcd_point_type");

    RCLCPP_INFO(this->get_logger(), "get param PCD file : %s", file_path.c_str());
    RCLCPP_INFO(this->get_logger(), "point_type : %s", point_type.c_str());

    std::unordered_map<std::string, std::function<bool()>> readers = {
        {"XYZ", [&] { return readPCDFile<pcl::PointXYZ>(file_path, output_frame_id, v3, qt); }},
        {"XYZRGB", [&] { return readPCDFile<pcl::PointXYZRGB>(file_path, output_frame_id, v3, qt); }},
        {"XYZI", [&] { return readPCDFile<pcl::PointXYZI>(file_path, output_frame_id, v3, qt); }},
    };

    auto it = readers.find(point_type);
    if (it == readers.end()) {
      RCLCPP_ERROR(this->get_logger(), "please set point_type 'XYZ' or 'XYZI' or 'XYZRGB'");
      rclcpp::shutdown();
      return;
    }

    if (!it->second()) {
      RCLCPP_ERROR(this->get_logger(), "Can not open PCD file.");
      rclcpp::shutdown();
      return;
    }

    origin_cloud_pub_->publish(origin_cloud_msg_);
  }

 private:
  template <typename PointT>
  bool readPCDFile(std::string file_path, std::string frame_id, Eigen::Vector3f trans_v3, Eigen::Quaternionf trans_q) {
    typename pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
    typename pcl::PointCloud<PointT>::Ptr transform_cloud(new pcl::PointCloud<PointT>);

    if (pcl::io::loadPCDFile<PointT>(file_path, *cloud) == -1) return false;
    cloud->header.frame_id = frame_id;

    pcl::transformPointCloud(*cloud, *transform_cloud, trans_v3, trans_q, true);
    transform_cloud->header.frame_id = frame_id;

    pcl::toROSMsg(*transform_cloud, origin_cloud_msg_);

    return true;
  }

  // string型からdouble arrayへの変換
  std::vector<double> parseArrayString(const std::string& input) {
    std::vector<double> result;
    std::string cleaned = input;

    std::stringstream ss(cleaned);
    std::string token;

    while (std::getline(ss, token, ',')) {
      // 空白を削除
      token.erase(std::remove_if(token.begin(), token.end(), ::isspace), token.end());

      if (!token.empty()) {
        try {
          result.push_back(std::stod(token));
        } catch (const std::exception& e) {
          std::cerr << "Warning: Failed to parse token '" << token << "' as double: " << e.what() << std::endl;
        }
      }
    }
    return result;
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr origin_cloud_pub_;
  sensor_msgs::msg::PointCloud2 origin_cloud_msg_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto PublishPCD_node = std::make_shared<PublishPCD>();

  rclcpp::spin(PublishPCD_node);
  rclcpp::shutdown();
  return 0;
}