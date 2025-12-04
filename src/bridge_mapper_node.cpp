#include <algorithm>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.h"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

class BridgeMapper : public rclcpp::Node
{
public:
  BridgeMapper()
  : Node("bridge_mapper"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_),
    global_map_(new pcl::PointCloud<pcl::PointXYZI>()),
    frame_count_(0)
  {
    using std::placeholders::_1;

    lidar_topic_ = this->declare_parameter<std::string>("lidar_topic", "/lidar_points");
    map_frame_   = this->declare_parameter<std::string>("map_frame",   "map");
    lidar_frame_override_ = this->declare_parameter<std::string>("lidar_frame", "");
    voxel_leaf_size_ = this->declare_parameter<double>("voxel_leaf_size", 0.1);
    downsample_interval_ = this->declare_parameter<int>("downsample_interval", 50);
    output_filename_ = this->declare_parameter<std::string>("output_filename", "bridge_map.pcd");

    lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      lidar_topic_, rclcpp::SensorDataQoS(),
      std::bind(&BridgeMapper::lidarCallback, this, _1));

    RCLCPP_INFO(this->get_logger(),
      "BridgeMapper started. Subscribing %s, map frame: %s",
      lidar_topic_.c_str(), map_frame_.c_str());
  }

  ~BridgeMapper()
  {
    saveMap();
  }

private:
  void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    geometry_msgs::msg::TransformStamped tf;
    const std::string source_frame =
      lidar_frame_override_.empty() ? msg->header.frame_id : lidar_frame_override_;
    try {
      tf = tf_buffer_.lookupTransform(
        map_frame_,
        source_frame,
        tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "TF lookup failed: %s", ex.what());
      return;
    }

    sensor_msgs::msg::PointCloud2 cloud_in_map;
    tf2::doTransform(*msg, cloud_in_map, tf);

    pcl::PointCloud<pcl::PointXYZI>::Ptr pcl_in(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::fromROSMsg(cloud_in_map, *pcl_in);

    *global_map_ += *pcl_in;

    ++frame_count_;
    if (downsample_interval_ > 0 && frame_count_ % downsample_interval_ == 0) {
      downsample();
      RCLCPP_INFO(this->get_logger(),
        "Accumulated %zu points", global_map_->points.size());
    }
  }

  void downsample()
  {
    if (global_map_->points.empty()) {
      return;
    }

    pcl::VoxelGrid<pcl::PointXYZI> vg;
    pcl::PointCloud<pcl::PointXYZI>::Ptr temp(new pcl::PointCloud<pcl::PointXYZI>());

    vg.setInputCloud(global_map_);
    const float leaf = static_cast<float>(std::max(voxel_leaf_size_, 0.01));
    vg.setLeafSize(leaf, leaf, leaf);
    vg.filter(*temp);
    global_map_ = temp;
  }

  void saveMap()
  {
    if (global_map_->points.empty()) {
      RCLCPP_WARN(this->get_logger(), "Global map is empty, not saving");
      return;
    }

    downsample();

    if (pcl::io::savePCDFileBinary(output_filename_, *global_map_) == 0) {
      RCLCPP_INFO(this->get_logger(),
        "Saved map to %s, points: %zu",
        output_filename_.c_str(), global_map_->points.size());
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to save map");
    }
  }

  std::string lidar_topic_;
  std::string map_frame_;
  std::string lidar_frame_override_;
  double voxel_leaf_size_;
  int downsample_interval_;
  std::string output_filename_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  pcl::PointCloud<pcl::PointXYZI>::Ptr global_map_;
  size_t frame_count_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BridgeMapper>());
  rclcpp::shutdown();
  return 0;
}
