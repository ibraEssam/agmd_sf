#include "agmd_sf/pose_graph_backend.hpp"
#include "agmd_sf/gtsam/gps_factor.hpp"
#include <gtsam/geometry/Rot3.h>
#include <memory>
#include <tf2/LinearMath/Quaternion.hpp>

namespace agmd_sf {

PoseGraphBackend::PoseGraphBackend() {
  initialEstimate_.insert(1, gtsam::Pose2(0, 0, 0)); // Initial pose at origin
  graph_.addPrior(
      1, gtsam::Pose2(0, 0, 0),
      noiseModel::Diagonal::Sigmas(Vector3(0.001, 0.001,
                                           0.001))); // Prior with small noise
  auto isam_params = ISAM2Params();
  isam_params.relinearizeThreshold = 0.01;
  isam_params.relinearizeSkip = 1;
  isam_params.factorization = ISAM2Params::CHOLESKY;
  isam_ = std::make_unique<ISAM2>(isam_params);
}

void PoseGraphBackend::processImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
  // TODO: Implement IMU processing for PoseGraph
  (void)msg; // Suppress unused parameter warning
}

void PoseGraphBackend::processGps(double x, double y, double) {
  // TODO: Implement GPS processing for PoseGraph
  auto unaryNoise =
      noiseModel::Diagonal::Sigmas(Vector2(0.001, 0.001)); // 10cm std on x,y
  graph_.emplace_shared<GPSFactor>(current_key_, x, y, unaryNoise);
}

void PoseGraphBackend::processOdom(
    const nav_msgs::msg::Odometry::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(odom_mutex_);
  odom_buffer_.push_back(msg);
  return;

  // auto odometryNoise = gtsam::noiseModel::Diagonal::Sigmas(
  //     gtsam::Vector3(msg->twist.covariance[0], msg->twist.covariance[7],
  //                    msg->twist.covariance[35]));
  // // Create odometry (Between) factors between consecutive poses
  // const auto &vel_x = msg->twist.twist.linear.x;
  // const auto &vel_y = msg->twist.twist.linear.y;
  // const auto &vel_theta = msg->twist.twist.angular.z;
  // graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose2>>(
  //     current_key_, current_key_ + 1, gtsam::Pose2(vel_x, vel_y, vel_theta),
  //     odometryNoise);
  // current_key_++; // Increment key for next pose
  // Rot3 R = Rot3::Quaternion(
  //     msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
  //     msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
  // initialEstimate_.insert(
  //     current_key_,
  //     gtsam::Pose2(msg->pose.pose.position.x, msg->pose.pose.position.y,
  //                  R.yaw())); // Add initial estimate for new pose
}

void PoseGraphBackend::optimize() {
  LevenbergMarquardtOptimizer optimizer(graph_, initialEstimate_);
  Values result = optimizer.optimize();
  initialEstimate_ = result;
  // log last pose estimate
  lastPose_ = result.at<gtsam::Pose2>(current_key_);
  graph_.saveGraph("pose_graph.dot"); // Optional: save graph for visualization
}

geometry_msgs::msg::TransformStamped PoseGraphBackend::getTransform() {
  geometry_msgs::msg::TransformStamped transform;
  transform.transform.translation.x = lastPose_.x();
  transform.transform.translation.y = lastPose_.y();
  transform.transform.translation.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0, 0, lastPose_.theta());
  transform.transform.rotation.x = q.x();
  transform.transform.rotation.y = q.y();
  transform.transform.rotation.z = q.z();
  transform.transform.rotation.w = q.w();
  return transform;
}

} // namespace agmd_sf
