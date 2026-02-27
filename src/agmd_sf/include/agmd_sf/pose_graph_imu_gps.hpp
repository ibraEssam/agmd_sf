#pragma once
#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>
#include <memory>
#include <mutex>
#include <vector>

#include "agmd_sf/backend_interface.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/header.hpp>

using namespace gtsam;
using symbol_shorthand::B; // imuBias::ConstantBias
using symbol_shorthand::V; // Vector3 velocity
using symbol_shorthand::X; // Pose3

namespace agmd_sf {

// Priors sigmas
constexpr auto VEL_PRIOR_NOISE_SIGMA = 0.01;
constexpr auto POSE_PRIOR_ROT_SIGMA = 0.01;
constexpr auto POSE_PRIOR_TRAN_SIGMA = 0.01;
// Bias prior sigmas — tuned for 1 Hz GPS / 30 Hz IMU.
// At Δt ≈ 1 s, the ImuFactor provides meaningful bias information, so
// these can be slightly looser than the 10 Hz GPS case.
// Keep ACCEL_BIAS_SIGMA ≤ typical cold-start accel bias (~0.05 m/s²).
// Keep GYRO_BIAS_SIGMA  ≤ typical cold-start gyro bias (~0.005 rad/s).
constexpr double ACCEL_BIAS_SIGMA = 0.05; // m/s²
constexpr double GYRO_BIAS_SIGMA = 0.005; // rad/s
static inline Vector3 fromRosVector(const geometry_msgs::msg::Vector3 &vec) {
  // Explicit construction — guaranteed to be a concrete Matrix<double,3,1>.
  return Vector3(vec.x, vec.y, vec.z);
}

class ImuGPSFactorGraph : public BackendInterface {
public:
  ImuGPSFactorGraph();
  ~ImuGPSFactorGraph() override = default;
  void processGps(double x, double y, double z) override;
  void optimize() override {};
  geometry_msgs::msg::TransformStamped getTransform() override;
  void processImu(const sensor_msgs::msg::Imu::SharedPtr msg) override;
  void processOdom(const nav_msgs::msg::Odometry::SharedPtr) override {}

private:
  void initPreIntegrationParams(const sensor_msgs::msg::Imu::SharedPtr msg);
  inline void resetPreintegrator() {
    imuPreintegrator_ = boost::make_shared<PreintegratedImuMeasurements>(
        preintParams_, currentBias_);
  }
  void addPriors();
  void updateISAM2(size_t extra_iterations);

  bool initialized_ = false;

  // ---- iSAM2 ----------------------------------------------
  std::unique_ptr<ISAM2> isam_;
  NonlinearFactorGraph pendingFactors_;
  Values pendingValues_;

  // ---- Current optimised state ----------------------------
  Key currentKey_;
  Pose3 currentPose_;
  Vector3 currentVelocity_;
  imuBias::ConstantBias currentBias_;

  // ---- IMU pre-integration --------------------------------
  boost::shared_ptr<PreintegrationParams> preintParams_;
  boost::shared_ptr<PreintegratedImuMeasurements> imuPreintegrator_;

  // ---- Sensor buffer (raw, pending GPS) -------------------
  mutable std::mutex mutex_;
  std::vector<sensor_msgs::msg::Imu::SharedPtr> imuBuffer_;
  double lastImuTimestamp_;
  double nominalImuHz_;

  // ---- Noise parameters -----------------------------------
  double accelBiasRWSigma_;
  double gyroBiasRWSigma_;
  SharedNoiseModel gpsNoise_;
};
} // namespace agmd_sf