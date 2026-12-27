// Copyright 2026 GarudaNEX contributors. BSD-3-Clause.
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

// The SDF scan origin and URDF lidar_link both lie 0.055 m above base_link.
// Replacing the simulator's scoped frame name requires no geometric transform.
class PointCloudFrameRelay : public rclcpp::Node
{
public:
  PointCloudFrameRelay() : Node("garudanex_pointcloud_frame_relay")
  {
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/points_raw", rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/points_gazebo", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::UniquePtr cloud) {
        cloud->header.frame_id = "lidar_link";
        pub_->publish(std::move(cloud));
      });
  }
private:
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudFrameRelay>());
  rclcpp::shutdown();
  return 0;
}
