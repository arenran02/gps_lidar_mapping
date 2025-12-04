#include <memory>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "tf2_ros/transform_broadcaster.h"

class GpsImuPoseBroadcaster : public rclcpp::Node
{
public:
  GpsImuPoseBroadcaster()
  : Node("gps_imu_pose_broadcaster"),
    tf_broadcaster_(std::make_shared<tf2_ros::TransformBroadcaster>(this))
  {
    using std::placeholders::_1;

    map_frame_  = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");

    gps_topic_  = this->declare_parameter<std::string>("gps_topic", "/fix");
    imu_topic_  = this->declare_parameter<std::string>("imu_topic", "/imu/data");

    gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      gps_topic_, 10, std::bind(&GpsImuPoseBroadcaster::gpsCallback, this, _1));
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, 50, std::bind(&GpsImuPoseBroadcaster::imuCallback, this, _1));

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&GpsImuPoseBroadcaster::publishTransform, this));

    RCLCPP_INFO(this->get_logger(),
      "gps_imu_pose_broadcaster started. GPS: %s, IMU: %s",
      gps_topic_.c_str(), imu_topic_.c_str());
  }

private:
  void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
  {
    latest_gps_ = *msg;
    if (!have_origin_) {
      if (std::isnan(msg->latitude) || std::isnan(msg->longitude)) {
        RCLCPP_WARN(this->get_logger(), "GPS NaN, skip origin set");
        return;
      }
      origin_lat_rad_ = msg->latitude  * deg2rad_;
      origin_lon_rad_ = msg->longitude * deg2rad_;
      origin_alt_     = msg->altitude;

      have_origin_ = true;
      RCLCPP_INFO(this->get_logger(),
        "Set GPS origin: lat=%.8f, lon=%.8f, alt=%.3f",
        msg->latitude, msg->longitude, msg->altitude);
    }
    have_gps_ = true;
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    latest_imu_ = *msg;
    have_imu_ = true;
  }

  void publishTransform()
  {
    if (!have_origin_ || !have_gps_ || !have_imu_) {
      return;
    }

    double lat_rad = latest_gps_.latitude  * deg2rad_;
    double lon_rad = latest_gps_.longitude * deg2rad_;
    double alt     = latest_gps_.altitude;

    double dlat = lat_rad - origin_lat_rad_;
    double dlon = lon_rad - origin_lon_rad_;

    double x = earth_radius_ * dlon * std::cos(origin_lat_rad_);
    double y = earth_radius_ * dlat;
    double z = alt - origin_alt_;

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = this->get_clock()->now();
    tf_msg.header.frame_id = map_frame_;
    tf_msg.child_frame_id  = base_frame_;

    tf_msg.transform.translation.x = x;
    tf_msg.transform.translation.y = y;
    tf_msg.transform.translation.z = z;

    tf_msg.transform.rotation = latest_imu_.orientation;

    tf_broadcaster_->sendTransform(tf_msg);
  }

  std::string map_frame_;
  std::string base_frame_;
  std::string gps_topic_;
  std::string imu_topic_;

  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  rclcpp::TimerBase::SharedPtr timer_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  sensor_msgs::msg::NavSatFix latest_gps_;
  sensor_msgs::msg::Imu latest_imu_;

  bool have_gps_ = false;
  bool have_imu_ = false;

  bool have_origin_ = false;
  double origin_lat_rad_ = 0.0;
  double origin_lon_rad_ = 0.0;
  double origin_alt_     = 0.0;

  const double deg2rad_ = M_PI / 180.0;
  const double earth_radius_ = 6378137.0;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GpsImuPoseBroadcaster>());
  rclcpp::shutdown();
  return 0;
}
