#ifndef AGMD_SF__LOCALIZATION_NODE_HPP_
#define AGMD_SF__LOCALIZATION_NODE_HPP_

#include <array>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2_ros/message_filter.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "agmd_sf/backend_interface.hpp"

namespace agmd_sf {

class LocalizationNode : public rclcpp_lifecycle::LifecycleNode {
public:
  explicit LocalizationNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~LocalizationNode() override = default;

protected:
  // Lifecycle callbacks
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &previous_state) override;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &previous_state) override;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &previous_state) override;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &previous_state) override;

private:
  // Callbacks
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void update();

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  // TF Broadcaster
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;

  // Backend
  std::unique_ptr<BackendInterface> backend_;

  // Parameters
  std::string backend_type_;
  std::string map_frame_;
  std::string base_link_frame_;
  rclcpp::Duration transform_timeout_ = rclcpp::Duration::from_seconds(0.1);

  // Timer for periodic transform publishing
  rclcpp::TimerBase::SharedPtr timer_;

  // GPS
  bool gps_initialized_ = false;
  std::array<double, 3> init_ecef_{};
  double init_lat_deg_ = 0.0;
  double init_lon_deg_ = 0.0;
};

} // namespace agmd_sf

#endif // AGMD_SF__LOCALIZATION_NODE_HPP_
