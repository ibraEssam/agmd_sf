#include "agmd_sf/localization_node.hpp"

#include "agmd_sf/utils.hpp"
#include <rclcpp/logging.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include "agmd_sf/ekf_backend.hpp"
#include "agmd_sf/pose_graph_imu_gps.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

using namespace std::chrono_literals;

namespace agmd_sf {

LocalizationNode::LocalizationNode(const rclcpp::NodeOptions &options)
    : LifecycleNode("localization_node", options) {
  RCLCPP_INFO(this->get_logger(), "LocalizationNode created");

  // Declare parameters
  this->declare_parameter("backend_type", "pose_graph");
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("base_link_frame", "base_link");
  this->declare_parameter("transform_timeout", 0.1); // in seconds
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LocalizationNode::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  RCLCPP_INFO(this->get_logger(), "Configuring LocalizationNode");

  // Get parameters
  backend_type_ = this->get_parameter("backend_type").as_string();
  map_frame_ = this->get_parameter("map_frame").as_string();
  base_link_frame_ = this->get_parameter("base_link_frame").as_string();
  const auto tmp_val = this->get_parameter("transform_timeout").as_double();
  transform_timeout_ = rclcpp::Duration::from_seconds(tmp_val);

  RCLCPP_INFO(this->get_logger(), "Backend type: %s", backend_type_.c_str());
  RCLCPP_INFO(this->get_logger(), "Map frame: %s", map_frame_.c_str());
  RCLCPP_INFO(this->get_logger(), "Base link frame: %s",
              base_link_frame_.c_str());

  // Initialize backend based on parameter
  if (backend_type_ == "ekf") {
    backend_ = std::make_unique<EKFBackend>();
    RCLCPP_INFO(this->get_logger(), "Using EKF backend");
  } else if (backend_type_ == "pose_graph") {
    backend_ = std::make_unique<ImuGPSFactorGraph>();
    RCLCPP_INFO(this->get_logger(), "Using PoseGraph backend");
  } else {
    RCLCPP_ERROR(this->get_logger(),
                 "Unknown backend type: %s. Using EKF as default.",
                 backend_type_.c_str());
    backend_ = std::make_unique<EKFBackend>();
  }

  // Create subscribers
  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", 10,
      std::bind(&LocalizationNode::imuCallback, this, std::placeholders::_1));

  gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      "/gps/fix", 10,
      std::bind(&LocalizationNode::gpsCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "odom", 10,
      std::bind(&LocalizationNode::odomCallback, this, std::placeholders::_1));

  // Create publisher for pose
  pose_pub_ =
      this->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 10);
  // Create TF broadcaster
  tf_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  RCLCPP_INFO(this->get_logger(), "LocalizationNode configured");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LocalizationNode::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  RCLCPP_INFO(this->get_logger(), "Activating LocalizationNode");

  // Create timer for periodic transform publishing (at 50 Hz)
  timer_ = this->create_wall_timer(100ms,
                                   std::bind(&LocalizationNode::update, this));

  RCLCPP_INFO(this->get_logger(), "LocalizationNode activated");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LocalizationNode::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  RCLCPP_INFO(this->get_logger(), "Deactivating LocalizationNode");

  // Stop the timer
  timer_.reset();

  RCLCPP_INFO(this->get_logger(), "LocalizationNode deactivated");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LocalizationNode::on_cleanup(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  RCLCPP_INFO(this->get_logger(), "Cleaning up LocalizationNode");

  // Reset all subscribers and publishers
  imu_sub_.reset();
  gps_sub_.reset();
  odom_sub_.reset();
  tf_broadcaster_.reset();
  tf_listener_.reset();
  backend_.reset();

  RCLCPP_INFO(this->get_logger(), "LocalizationNode cleaned up");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LocalizationNode::on_shutdown(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  RCLCPP_INFO(this->get_logger(), "Shutting down LocalizationNode");

  // Reset everything
  timer_.reset();
  imu_sub_.reset();
  gps_sub_.reset();
  odom_sub_.reset();
  tf_broadcaster_.reset();
  tf_listener_.reset();
  backend_.reset();

  RCLCPP_INFO(this->get_logger(), "LocalizationNode shutdown complete");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

void LocalizationNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
  // transform the message to base_link frame if necessary
  geometry_msgs::msg::TransformStamped tf_msg;
  try {
    tf_msg = tf_->lookupTransform(base_link_frame_, "imu_link", rclcpp::Time(0),
                                  transform_timeout_);
  } catch (tf2::TransformException &ex) {
    RCLCPP_WARN(this->get_logger(),
                "Could not transform IMU data from frame '%s' to '%s': %s",
                msg->header.frame_id.c_str(), base_link_frame_.c_str(),
                ex.what());
    return;
  }
  auto imu_base_link = std::make_shared<sensor_msgs::msg::Imu>();
  tf2::doTransform(*msg, *imu_base_link, tf_msg);
  imu_base_link->header.stamp = msg->header.stamp;
  if (backend_) {
    RCLCPP_DEBUG(this->get_logger(),
                 "Received IMU data in frame '%s', transformed to '%s' "
                 "timestamp: %d.%d original timestamp: %d.%d",
                 msg->header.frame_id.c_str(), base_link_frame_.c_str(),
                 imu_base_link->header.stamp.sec,
                 imu_base_link->header.stamp.nanosec, msg->header.stamp.sec,
                 msg->header.stamp.nanosec);

    backend_->processImu(imu_base_link);
  }
}

void LocalizationNode::gpsCallback(
    const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
  // Skip invalid fixes
  if (msg->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
    RCLCPP_WARN(this->get_logger(), "GPS: no fix, skipping.");
    return;
  }

  const auto ecef = llaToEcef(msg->latitude, msg->longitude, msg->altitude);

  if (!gps_initialized_) {
    init_ecef_ = ecef;
    init_lat_deg_ = msg->latitude;
    init_lon_deg_ = msg->longitude;
    gps_initialized_ = true;
    RCLCPP_INFO(this->get_logger(), "GPS reference point set.");
    return;
  }

  // ECEF delta
  const double dx = ecef[0] - init_ecef_[0];
  const double dy = ecef[1] - init_ecef_[1];
  const double dz = ecef[2] - init_ecef_[2];

  // Rotate into local ENU — Z now points straight up, matching MakeSharedU
  const auto enu = ecefDeltaToEnu(init_lat_deg_, init_lon_deg_, dx, dy, dz);

  RCLCPP_INFO(this->get_logger(),
              "GPS ENU: E=%.3f  N=%.3f  U=%.3f  (lat=%.6f lon=%.6f alt=%.1f)",
              enu[0], enu[1], enu[2], msg->latitude, msg->longitude,
              msg->altitude);

  if (backend_) {
    backend_->processGps(enu[0], enu[1], enu[2]);
  }
}

void LocalizationNode::odomCallback(
    const nav_msgs::msg::Odometry::SharedPtr msg) {
  if (backend_) {
    RCLCPP_DEBUG(this->get_logger(),
                 "Received Odometry data: position=(%.2f, %.2f, %.2f)",
                 msg->pose.pose.position.x, msg->pose.pose.position.y,
                 msg->pose.pose.position.z);
    backend_->processOdom(msg);
  }
}

void LocalizationNode::update() {
  if (!backend_) {
    return;
  }
  backend_->optimize(); // Ensure we have the latest optimized pose before
  // publishing

  auto transform = backend_->getTransform();
  transform.header.stamp = this->now();
  transform.header.frame_id = map_frame_;
  transform.child_frame_id = base_link_frame_;

  // tf_broadcaster_->sendTransform(transform);

  // Also publish pose for visualization
  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header = transform.header;
  pose_msg.pose.position.x = transform.transform.translation.x;
  pose_msg.pose.position.y = transform.transform.translation.y;
  pose_msg.pose.position.z = transform.transform.translation.z;
  pose_msg.pose.orientation = transform.transform.rotation;
  pose_pub_->publish(pose_msg);
}

} // namespace agmd_sf

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(agmd_sf::LocalizationNode)
