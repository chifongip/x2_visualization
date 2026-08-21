#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include <pcl/PCLPointCloud2.h>
#include <pcl/filters/passthrough.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace x2_visualization
{

class StaticPcdPublisher : public rclcpp::Node
{
public:
  StaticPcdPublisher()
  : Node("static_pcd_publisher")
  {
    const auto pcd_file = declare_parameter<std::string>("pcd_file", "");
    const auto frame_id = declare_parameter<std::string>("frame_id", "map");
    const auto topic =
        declare_parameter<std::string>("topic", "/viz/static_map");
    const auto min_z = declare_parameter<double>("min_z", -1000.0);
    const auto max_z = declare_parameter<double>("max_z", 1000.0);

    if (pcd_file.empty() || frame_id.empty() || topic.empty()) {
      throw std::invalid_argument(
          "pcd_file, frame_id, and topic must not be empty");
    }
    if (!std::isfinite(min_z) || !std::isfinite(max_z) || min_z > max_z) {
      throw std::invalid_argument("min_z and max_z must be finite and ordered");
    }

    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.transient_local().reliable();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic, qos);

    pcl::PCLPointCloud2 cloud;
    if (pcl::io::loadPCDFile(pcd_file, cloud) < 0) {
      throw std::runtime_error("Unable to load PCD file: " + pcd_file);
    }

    auto cloud_ptr = std::make_shared<pcl::PCLPointCloud2>(cloud);
    pcl::PassThrough<pcl::PCLPointCloud2> z_filter;
    z_filter.setInputCloud(cloud_ptr);
    z_filter.setFilterFieldName("z");
    z_filter.setFilterLimits(static_cast<float>(min_z), static_cast<float>(max_z));

    pcl::PCLPointCloud2 filtered_cloud;
    z_filter.filter(filtered_cloud);

    sensor_msgs::msg::PointCloud2 message;
    pcl_conversions::fromPCL(filtered_cloud, message);
    message.header.frame_id = frame_id;
    message.header.stamp = now();
    publisher_->publish(message);

    RCLCPP_INFO(
      get_logger(), "Published %ux%u points from %s on %s in frame %s after Z crop [%.3f, %.3f]",
      message.width, message.height, pcd_file.c_str(), topic.c_str(), frame_id.c_str(), min_z, max_z);
  }

private:
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};

}  // namespace x2_visualization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<x2_visualization::StaticPcdPublisher>());
  rclcpp::shutdown();
  return 0;
}
