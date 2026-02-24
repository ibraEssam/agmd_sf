#ifndef AGMD_SF__BACKEND_INTERFACE_HPP_
#define AGMD_SF__BACKEND_INTERFACE_HPP_

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
namespace agmd_sf {

class BackendInterface {
public:
  virtual ~BackendInterface() = default;

  virtual void processImu(const sensor_msgs::msg::Imu::SharedPtr msg) = 0;
  /**
   * @brief
   *
   * @param x
   * @param y
   * @param z
   */
  virtual void processGps(double x, double y, double z) = 0;
  virtual void processOdom(const nav_msgs::msg::Odometry::SharedPtr msg) = 0;
  virtual void optimize() {}
  virtual geometry_msgs::msg::TransformStamped getTransform() = 0;
};

} // namespace agmd_sf

#endif // AGMD_SF__BACKEND_INTERFACE_HPP_
