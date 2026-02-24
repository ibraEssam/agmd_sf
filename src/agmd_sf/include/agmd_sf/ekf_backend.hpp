#ifndef AGMD_SF__EKF_BACKEND_HPP_
#define AGMD_SF__EKF_BACKEND_HPP_

#include "agmd_sf/backend_interface.hpp"

namespace agmd_sf
{

class EKFBackend : public BackendInterface
{
public:
  EKFBackend() = default;
  ~EKFBackend() override = default;

  void processImu(const sensor_msgs::msg::Imu::SharedPtr msg) override;
  void processGps(double x, double y, double z) override;
  void processOdom(const nav_msgs::msg::Odometry::SharedPtr msg) override;
  geometry_msgs::msg::TransformStamped getTransform() override;

private:
  // TODO: Add EKF state and implementation
};

}  // namespace agmd_sf

#endif  // AGMD_SF__EKF_BACKEND_HPP_
