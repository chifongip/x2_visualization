#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

namespace x2_visualization
{

class OccupancyGridZOffset : public rclcpp::Node
{
public:
  OccupancyGridZOffset()
  : Node("occupancy_grid_z_offset")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "");
    const auto output_topic = declare_parameter<std::string>("output_topic", "");
    const auto source_transient_local = declare_parameter<bool>(
      "source_transient_local", false);
    z_offset_ = declare_parameter<double>("z_offset", 0.0);

    if (input_topic.empty() || output_topic.empty()) {
      throw std::invalid_argument("input_topic and output_topic must not be empty");
    }
    if (!std::isfinite(z_offset_)) {
      throw std::invalid_argument("z_offset must be finite");
    }

    rclcpp::QoS input_qos(rclcpp::KeepLast(1));
    input_qos.reliable();
    if (source_transient_local) {
      input_qos.transient_local();
    }

    rclcpp::QoS output_qos(rclcpp::KeepLast(1));
    output_qos.transient_local().reliable();
    publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      output_topic, output_qos);
    subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      input_topic, input_qos,
      std::bind(&OccupancyGridZOffset::gridCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "Republishing %s on %s with a %.3f m visualization Z offset",
      input_topic.c_str(), output_topic.c_str(), z_offset_);
  }

private:
  void gridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr message)
  {
    auto output = *message;
    output.info.origin.position.z += z_offset_;
    publisher_->publish(output);
  }

  double z_offset_{0.0};
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr subscription_;
};

}  // namespace x2_visualization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<x2_visualization::OccupancyGridZOffset>());
  rclcpp::shutdown();
  return 0;
}
