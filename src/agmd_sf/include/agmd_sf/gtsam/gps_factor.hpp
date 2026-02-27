#pragma once
#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
/*******************************************************
 * This file defines a custom GPS factor for GTSAM.
 * It models a GPS measurement as a factor that directly
 * constrains the (x, y) position of a Pose2 variable.
 *
 * The error function is defined as:
 *   error = [pose.x - gps_x, pose.y - gps_y]
 *
 * The Jacobian of this error with respect to the Pose2 variable
 * is:
 *   H = [[1, 0, 0],
 *        [0, 1, 0]]
 * This factor can be used in a pose graph optimization to incorporate
 * GPS measurements as constraints on the robot's position.
 * Note that this factor only constrains the (x, y) position and does not
 * directly constrain the orientation (theta) of the Pose2 variable. The
 *orientation can be indirectly constrained through other factors (e.g.,
 *odometry) that connect the Pose2 variables together. Example usage: auto
 *gps_factor = std::make_shared<GPSFactor>(key, gps_x, gps_y, noise_model);
 *   graph.add(gps_factor);
 *********************************************************/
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
} // namespace agmd_sf