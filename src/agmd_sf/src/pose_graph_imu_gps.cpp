#include "agmd_sf/pose_graph_imu_gps.hpp"
#include <cassert>
#include <cstddef>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/navigation/PreintegrationParams.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <iostream>
#include <mutex>
namespace agmd_sf {

ImuGPSFactorGraph::ImuGPSFactorGraph()
    : currentKey_(0), currentPose_(Pose3()), currentVelocity_(Vector3::Zero()),
      currentBias_(imuBias::ConstantBias()), lastImuTimestamp_(-1.0),
      nominalImuHz_(30.0), accelBiasRWSigma_(0.001), gyroBiasRWSigma_(1e-4) {

  // Isam2 parameters
  auto isam_params = ISAM2Params();
  isam_params.relinearizeThreshold = 0.01;
  isam_params.relinearizeSkip = 10;
  isam_params.factorization = ISAM2Params::CHOLESKY;
  isam_ = std::make_unique<ISAM2>(isam_params);

  // pre-integration parameters
  preintParams_ = PreintegrationParams::MakeSharedU();

  // GPS noise
  gpsNoise_ =
      noiseModel::Isotropic::Sigma(3, 0.5); // 0.5 m std dev — tune as needed

  addPriors();
  updateISAM2(0);
}

void ImuGPSFactorGraph::initPreIntegrationParams(
    const sensor_msgs::msg::Imu::SharedPtr msg) {
  // Guard against IMU drivers that leave covariance arrays as all-zeros.
  // A zero covariance matrix means infinite information — it makes the
  // pre-integration Hessian singular. Fall back to a safe diagonal if so.
  const auto rawAccelCov = Matrix3(msg->linear_acceleration_covariance.data());
  const auto rawGyroCov = Matrix3(msg->angular_velocity_covariance.data());

  const bool accelCovValid = rawAccelCov.diagonal().minCoeff() > 0.0;
  const bool gyroCovValid = rawGyroCov.diagonal().minCoeff() > 0.0;

  preintParams_->setAccelerometerCovariance(
      accelCovValid
          ? rawAccelCov
          : Matrix3::Identity() * (0.1 * 0.1)); // 0.01 m/s²/√Hz fallback

  preintParams_->setGyroscopeCovariance(
      gyroCovValid
          ? rawGyroCov
          : Matrix3::Identity() * (0.1 * 0.1)); // 0.001 rad/s/√Hz fallback

  preintParams_->setIntegrationCovariance(
      Matrix33::Identity() * 0.1 * 0.1); // 0.1 m/s²/√Hz integration noise

  if (!accelCovValid || !gyroCovValid) {
    std::cerr << "[WARN] ImuGPSFactorGraph: IMU covariance array is all-zeros "
              << "(driver did not fill it). Using fallback noise values.\n";
  }

  // FIX: Now that covariances are set, create the pre-integrator.
  // This is the correct place — previously resetPreintegrator() was called in
  // the constructor before covariances were populated, so the first integration
  // window used wrong (default) covariances.
  resetPreintegrator();
}

void ImuGPSFactorGraph::addPriors() {
  // Add Pose prior
  const auto posePriorNoise = noiseModel::Diagonal::Sigmas(
      (Vector(6) << POSE_PRIOR_ROT_SIGMA, POSE_PRIOR_ROT_SIGMA,
       POSE_PRIOR_ROT_SIGMA, POSE_PRIOR_TRAN_SIGMA, POSE_PRIOR_TRAN_SIGMA,
       POSE_PRIOR_TRAN_SIGMA)
          .finished());
  pendingFactors_.add(PriorFactor<Pose3>(X(0), Pose3(), posePriorNoise));
  pendingValues_.insert(X(0), Pose3());

  // Add Velocity prior
  const auto velPriorNoise =
      noiseModel::Isotropic::Sigma(3, VEL_PRIOR_NOISE_SIGMA);
  pendingFactors_.add(
      PriorFactor<Vector3>(V(0), Vector3::Zero(), velPriorNoise));
  // Vector3::Zero() returns an Eigen expression type; convert to a plain
  // Vector3 before inserting into Values to avoid instantiating
  // GenericValue with an unsupported template parameter.
  pendingValues_.insert(V(0), Vector3::Zero().eval());

  // IMU Bias
  const auto biasPriorNoise = noiseModel::Diagonal::Sigmas(
      (Vector(6) << ACCEL_BIAS_SIGMA, ACCEL_BIAS_SIGMA, ACCEL_BIAS_SIGMA,
       GYRO_BIAS_SIGMA, GYRO_BIAS_SIGMA, GYRO_BIAS_SIGMA)
          .finished());
  pendingFactors_.add(PriorFactor<imuBias::ConstantBias>(
      B(0), imuBias::ConstantBias(), biasPriorNoise));
  pendingValues_.insert(B(0), imuBias::ConstantBias());
}

void ImuGPSFactorGraph::updateISAM2(size_t extra_iterations) {
  isam_->update(pendingFactors_, pendingValues_);
  pendingValues_ = Values();
  pendingFactors_ = NonlinearFactorGraph();

  for (size_t i = 0; i < extra_iterations; ++i) {
    isam_->update();
  }
}

void ImuGPSFactorGraph::processImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  const double timestamp =
      msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
  const double dt = (timestamp - lastImuTimestamp_);
  lastImuTimestamp_ = timestamp;

  if (!initialized_) {
    initPreIntegrationParams(msg);
    resetPreintegrator();
    initialized_ = true;
    return;
  }
  imuPreintegrator_->integrateMeasurement(
      fromRosVector(msg->linear_acceleration),
      fromRosVector(msg->angular_velocity), dt);

  imuBuffer_.push_back(msg);
}

void ImuGPSFactorGraph::processGps(double x, double y, double z) {
  std::lock_guard<std::mutex> lock(mutex_);

  if (imuBuffer_.empty()) {
    return;
  }

  // Guard: require a minimum integration window before the first keyframe.
  // If the ImuFactor has integrated less than ~50 ms of data, its Jacobian
  // w.r.t. bias is near-zero and b0 becomes underconstrained even with a
  // prior on it.  Five samples at 100 Hz = 50 ms minimum.
  const double deltaTij = imuPreintegrator_->deltaTij();
  const double minWindow = 5.0 / nominalImuHz_;
  if (deltaTij < minWindow) {
    return;
  }

  const Key prevKey = currentKey_;
  const Key newKey = ++currentKey_;

  const NavState prevState(currentPose_, currentVelocity_);
  const NavState predState =
      imuPreintegrator_->predict(prevState, currentBias_);
  pendingValues_.insert(X(newKey), predState.pose());
  pendingValues_.insert(V(newKey), predState.v());
  pendingValues_.insert(B(newKey), currentBias_); // bias evolves slowly

  const auto &preint =
      dynamic_cast<const PreintegratedImuMeasurements &>(*imuPreintegrator_);

  pendingFactors_.add(ImuFactor(X(prevKey), V(prevKey), X(newKey), V(newKey),
                                B(prevKey), preint));

  // Bias random-walk factor.
  //     Noise scales with sqrt(Δt) — Wiener process model.
  const double safeDeltaTij = std::max(deltaTij, 1.0 / nominalImuHz_);
  const double sqrtDt = std::sqrt(safeDeltaTij);
  const double accelBiasSigma = std::max(accelBiasRWSigma_ * sqrtDt, 1e-3);
  const double gyroBiasSigma = std::max(gyroBiasRWSigma_ * sqrtDt, 1e-4);

  const auto biasNoise = noiseModel::Diagonal::Sigmas(
      (Vector(6) << accelBiasSigma, accelBiasSigma, accelBiasSigma,
       gyroBiasSigma, gyroBiasSigma, gyroBiasSigma)
          .finished());

  pendingFactors_.add(BetweenFactor<imuBias::ConstantBias>(
      B(prevKey), B(newKey),
      imuBias::ConstantBias(), // zero expected drift
      biasNoise));

  // GPS factor
  pendingFactors_.add(GPSFactor(X(newKey), Point3(x, y, z), gpsNoise_));

  updateISAM2(3);

  currentPose_ = isam_->calculateEstimate<Pose3>(X(newKey));
  currentVelocity_ = isam_->calculateEstimate<Vector3>(V(newKey));
  currentBias_ = isam_->calculateEstimate<imuBias::ConstantBias>(B(newKey));

  imuBuffer_.clear();
  resetPreintegrator();
}

geometry_msgs::msg::TransformStamped ImuGPSFactorGraph::getTransform() {
  geometry_msgs::msg::TransformStamped transform;
  transform.transform.translation.x = currentPose_.x();
  transform.transform.translation.y = currentPose_.y();
  transform.transform.translation.z = currentPose_.z();

  const gtsam::Quaternion q = currentPose_.rotation().toQuaternion();
  transform.transform.rotation.x = q.x();
  transform.transform.rotation.y = q.y();
  transform.transform.rotation.z = q.z();
  transform.transform.rotation.w = q.w();
  return transform;
}

} // namespace agmd_sf