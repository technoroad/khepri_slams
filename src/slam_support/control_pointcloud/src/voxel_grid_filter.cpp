#include <pcl/kdtree/kdtree_flann.h>

#define PCL_NO_PRECOMPILE
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/range_image/range_image.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>

#include <pcl/filters/impl/passthrough.hpp>
#include <pcl/filters/impl/radius_outlier_removal.hpp>
#include <pcl/filters/impl/voxel_grid.hpp>
#include <pcl/search/impl/search.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class VoxelGridFilterNode : public rclcpp::Node {
 public:
  VoxelGridFilterNode() : Node("voxel_grid_filter") {
    filtered_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("filtered_cloud", 10);
    cloud_sub_ =
        this->create_subscription<sensor_msgs::msg::PointCloud2>("cloud", 10, std::bind(&VoxelGridFilterNode::CloudCb, this, std::placeholders::_1));

    leaf_size_x_ = this->declare_parameter<double>("leaf_size_x", 0.05);
    leaf_size_y_ = this->declare_parameter<double>("leaf_size_y", 0.05);
    leaf_size_z_ = this->declare_parameter<double>("leaf_size_z", 0.05);
  }

 private:
  template <typename PointT>
  void VoxelGridFilter(const typename pcl::PointCloud<PointT>::Ptr& in_cloud, typename pcl::PointCloud<PointT>::Ptr& out_cloud) {
    typename pcl::VoxelGrid<PointT> vg;
    vg.setInputCloud(in_cloud);
    vg.setLeafSize(leaf_size_x_, leaf_size_y_, leaf_size_z_);
    vg.filter(*out_cloud);
  }

  template <typename PointT>
  void publishFilteredCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    typename pcl::PointCloud<PointT>::Ptr cloud(new typename pcl::PointCloud<PointT>);
    pcl::fromROSMsg(*msg, *cloud);

    typename pcl::PointCloud<PointT>::Ptr filtered_cloud(new typename pcl::PointCloud<PointT>);
    VoxelGridFilter<PointT>(cloud, filtered_cloud);

    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(*filtered_cloud, cloud_msg);

    filtered_cloud_pub_->publish(cloud_msg);
  }

  void CloudCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    bool not_break = true;
    for (auto filed : msg->fields) {
      if (filed.name == "intensity") {
        publishFilteredCloud<pcl::PointXYZI>(msg);
        not_break = false;
        break;
      } else if (filed.name == "rgb") {
        publishFilteredCloud<pcl::PointXYZRGB>(msg);
        not_break = false;
        break;
      }
    }

    if (not_break) {
      publishFilteredCloud<pcl::PointXYZ>(msg);
    }
  }

  double leaf_size_x_, leaf_size_y_, leaf_size_z_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_cloud_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto voxel_grid_filter_node = std::make_shared<VoxelGridFilterNode>();

  rclcpp::spin(voxel_grid_filter_node);
  rclcpp::shutdown();
  return 0;
}