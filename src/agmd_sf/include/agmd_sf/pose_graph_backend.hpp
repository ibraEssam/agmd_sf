#ifndef AGMD_SF__POSE_GRAPH_BACKEND_HPP_
#define AGMD_SF__POSE_GRAPH_BACKEND_HPP_

#include "agmd_sf/backend_interface.hpp"
#include <gtsam/base/Matrix.h>
#include <gtsam/base/types.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/ISAM2Params.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/dataset.h>
/* ----------------------------------------------------------------------------

* GTSAM Copyright 2010, Georgia Tech Research Corporation,
* Atlanta, Georgia 30332-0415
* All Rights Reserved
* Authors: Frank Dellaert, et al. (see THANKS for the full author list)

* See LICENSE for the license information

* -------------------------------------------------------------------------- */

/**
 * @file LocalizationExample.cpp
 * @brief Simple robot localization example, with three "GPS-like" measurements
 * @author Frank Dellaert
 */

/**
 * A simple 2D pose slam example with "GPS" measurements
 *  - The robot moves forward 2 meter each iteration
 *  - The robot initially faces along the X axis (horizontal, to the right in
 * 2D)
 *  - We have full odometry between pose
 *  - We have "GPS-like" measurements implemented with a custom factor
 */

// We will use Pose2 variables (x, y, theta) to represent the robot positions
#include <gtsam/geometry/Pose2.h>

// We will use simple integer Keys to refer to the robot poses.
#include <gtsam/inference/Key.h>

// As in OdometryExample.cpp, we use a BetweenFactor to model odometry
// measurements.
#include <gtsam/slam/BetweenFactor.h>

// We add all facors to a Nonlinear Factor Graph, as our factors are nonlinear.
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

// The nonlinear solvers within GTSAM are iterative solvers, meaning they
// linearize the nonlinear functions around an initial linearization point, then
// solve the linear system to update the linearization point. This happens
// repeatedly until the solver converges to a consistent set of variable values.
// This requires us to specify an initial guess for each variable, held in a
// Values container.
#include <gtsam/nonlinear/Values.h>

// Finally, once all of the factors have been added to our factor graph, we will
// want to solve/optimize to graph to find the best (Maximum A Posteriori) set
// of variable values. GTSAM includes several nonlinear optimizers to perform
// this step. Here we will use the standard Levenberg-Marquardt solver
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>

// Once the optimized values have been calculated, we can also calculate the
// marginal covariance of desired variables
#include <gtsam/nonlinear/Marginals.h>

using namespace std;
using namespace gtsam;

// Before we begin the example, we must create a custom unary factor to
// implement a "GPS-like" functionality. Because standard GPS measurements
// provide information only on the position, and not on the orientation, we
// cannot use a simple prior to properly model this measurement.
//
// The factor will be a unary factor, affect only a single system variable. It
// will also use a standard Gaussian noise model. Hence, we will derive our new
// factor from the NoiseModelFactorN.
#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
using namespace gtsam;
namespace agmd_sf {

class GPSFactor : public NoiseModelFactorN<Pose2> {
private:
  double m_x;
  double m_y;

public:
  GPSFactor(Key j, double x, double y, const SharedNoiseModel &model)
      : NoiseModelFactorN<Pose2>(model, j), m_x(x), m_y(y) {}
  Vector evaluateError(const Pose2 &q, OptionalMatrix<Pose2> H) const {
    const Rot2 &R = q.rotation();
    if (H) {
      *H = (Matrix(2, 3) << R.c(), -R.s(), 0.0, R.s(), R.c(), 0.0).finished();
    }
    return (Vector(2) << q.x() - m_x, q.y() - m_y).finished();
  }
};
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
  NonlinearFactorGraph graph_;
  Key current_key_ = 1; // Start with key 1 for the first pose
  Values initialEstimate_;
  Pose2 lastPose_;
};

} // namespace agmd_sf

#endif // AGMD_SF__POSE_GRAPH_BACKEND_HPP_
