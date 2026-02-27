#ifndef AGMD_SF__POSE_GRAPH_BACKEND_HPP_
#define AGMD_SF__POSE_GRAPH_BACKEND_HPP_

#include "agmd_sf/backend_interface.hpp"
#include <gtsam/base/Matrix.h>
#include <gtsam/base/types.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Key.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/ISAM2Params.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/dataset.h>
#include <mutex>

using namespace gtsam;
namespace agmd_sf {

class PoseGraphBackend : public BackendInterface {
public:
  PoseGraphBackend();
  ~PoseGraphBackend() override = default;

  void processImu(const sensor_msgs::msg::Imu::SharedPtr msg) override;
  void processGps(double x, double y, double z) override;
  void processOdom(const nav_msgs::msg::Odometry::SharedPtr msg) override;
  geometry_msgs::msg::TransformStamped getTransform() override;
  void optimize() override;

private:
  NonlinearFactorGraph pending_factors_;
  Values pending_values_;
  std::unique_ptr<ISAM2> isam_;
  Key current_key_ = 1; // Start with key 1 for the first pose
  Pose2 lastPose_;

  // Sensors data buffers
  std::mutex odom_mutex_;
  std::vector<nav_msgs::msg::Odometry::SharedPtr> odom_buffer_;
};

} // namespace agmd_sf

#endif // AGMD_SF__POSE_GRAPH_BACKEND_HPP_
