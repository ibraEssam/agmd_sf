#include "agmd_sf/ekf_backend.hpp"

namespace agmd_sf {

void EKFBackend::processImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
  // TODO: Implement IMU processing for EKF
  (void)msg; // Suppress unused parameter warning
}

void EKFBackend::processGps(double x, double y, double z) {
  // TODO: Implement GPS processing for EKF
  (void)x;
  (void)y;
  (void)z; // Suppress unused parameter warnings
}

geometry_msgs::msg::TransformStamped EKFBackend::getTransform() {
  // TODO: Implement transform computation
  geometry_msgs::msg::TransformStamped transform;
  return transform;
}

void EKFBackend::processOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
  (void)msg; // Suppress unused parameter warning
}

} // namespace agmd_sf
