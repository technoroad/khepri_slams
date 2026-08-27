
#include <tf2/convert.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#define PCL_NO_PRECOMPILE
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

/**
 * 入力点群データを指定フレームに変換し出力するNode
 */
class ConvPC : public rclcpp::Node {
 public:
  ConvPC() : Node("convert_point_cloud_node") {
    auto hz = this->declare_parameter<double>("hz", 1);

    param_dict_["output_frame_id"] = rclcpp::ParameterValue(this->declare_parameter<std::string>("output_frame_id", "map"));

    cloud_pub_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("out_cloud", rclcpp::SensorDataQoS());

    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("in_cloud", 1, std::bind(&ConvPC::CloudCb, this, std::placeholders::_1));

    reset_param_handler_ = this->add_on_set_parameters_callback(std::bind(&ConvPC::parameter_callback, this, std::placeholders::_1));

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

 private:
  rcl_interfaces::msg::SetParametersResult parameter_callback(const std::vector<rclcpp::Parameter>& parameters) {
    auto result = rcl_interfaces::msg::SetParametersResult();
    result.successful = true;
    for (auto v : parameters) {
      param_dict_[v.get_name()] = v.get_parameter_value();
      RCLCPP_INFO(this->get_logger(), "update param %s : %lf", v.get_name().c_str(), v.as_double());
    }

    return result;
  }

  /**
   * サブスクライブしたデータをTF変換後、パブリッシュする
   */
  void CloudCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *cloud);
    std::string output_frame = param_dict_["output_frame_id"].get<std::string>();

    static geometry_msgs::msg::TransformStamped t;
    pcl::PointCloud<pcl::PointXYZI>::Ptr transform_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    if (output_frame != cloud->header.frame_id) {
      try {
        t = tf_buffer_->lookupTransform(output_frame, cloud->header.frame_id, tf2::TimePointZero);
        auto v3 = Eigen::Vector3f(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
        auto qt = Eigen::Quaternionf(t.transform.rotation.w, t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z);
        pcl::transformPointCloud(*cloud, *transform_cloud, v3, qt, true);
        transform_cloud->header.frame_id = output_frame;
      } catch (const tf2::TransformException& ex) {
        RCLCPP_INFO(this->get_logger(), "Could not transform %s to %s: %s", output_frame.c_str(), cloud->header.frame_id.c_str(), ex.what());
        return;
      }
    } else {
      transform_cloud = cloud;
    }

    sensor_msgs::msg::PointCloud2 origin_cloud, filtered_cloud, filtered_cloud2;
    pcl::toROSMsg(*transform_cloud, origin_cloud);
    cloud_pub_->publish(origin_cloud);
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;

  rclcpp::TimerBase::SharedPtr timer_;
  OnSetParametersCallbackHandle::SharedPtr reset_param_handler_;

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  std::map<std::string, rclcpp::ParameterValue> param_dict_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto ConvPC_node = std::make_shared<ConvPC>();

  rclcpp::spin(ConvPC_node);
  rclcpp::shutdown();
  return 0;
}