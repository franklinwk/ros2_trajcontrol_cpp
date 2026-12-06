#include "trajcontrol_cpp/step_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace trajcontrol_cpp
{

namespace
{
// Tip components in the cost: x, z, horizontal angle, vertical angle
const int kCostRows[4] = {0, 2, 3, 4};
const double kTolerance = 1e-12;   // [mm]
const int kMaxIterations = 100000;
}  // namespace

StepPrediction solveStep(
  const Jacobian & jacobian, const Vector5 & tip, const Vector3 & robot, const Vector5 & goal,
  int horizon, double insertion_step, const Vector2 & lower, const Vector2 & upper,
  const StepControllerOptions & options)
{
  if (horizon < 1) {
    throw std::invalid_argument("solveStep: horizon must be at least 1");
  }
  const int n = 2 * horizon;

  // Cost terms: residual r_k = A u_k - b_k, with u_k = robot (x, z) at step k
  Eigen::Matrix<double, 4, 2> a;
  Vector4 insertion_effect, tip_minus_goal;
  for (int i = 0; i < 4; ++i) {
    const int row = kCostRows[i];
    a(i, 0) = jacobian(row, 0);
    a(i, 1) = jacobian(row, 2);
    insertion_effect(i) = jacobian(row, 1) * insertion_step;
    tip_minus_goal(i) = tip(row) - goal(row);
  }
  const Vector2 robot_xz(robot.x(), robot.z());
  const Eigen::Matrix4d w = options.weights.asDiagonal();
  const Eigen::Matrix2d ata = a.transpose() * w * a;

  // Quadratic program: minimize u' Q u - 2 c' u within the bounds
  Eigen::MatrixXd q = Eigen::MatrixXd::Zero(n, n);
  Eigen::VectorXd c = Eigen::VectorXd::Zero(n);
  for (int k = 0; k < horizon; ++k) {
    const Vector4 b = -(tip_minus_goal - a * robot_xz + (k + 1) * insertion_effect);
    q.block<2, 2>(2 * k, 2 * k) += ata;
    c.segment<2>(2 * k) += a.transpose() * w * b;
  }
  // Smoothness: weight * sum_k |u_k - u_(k-1)|^2, with u_(-1) the current robot position
  const double s = options.smoothness_weight;
  if (s > 0.0) {
    // Term k: |u_k|^2 + |u_(k-1)|^2 - 2 u_k . u_(k-1); for k = 0, u_(-1) is fixed
    for (int k = 0; k < horizon; ++k) {
      q.block<2, 2>(2 * k, 2 * k) += s * Eigen::Matrix2d::Identity();
      if (k > 0) {
        q.block<2, 2>(2 * (k - 1), 2 * (k - 1)) += s * Eigen::Matrix2d::Identity();
        q.block<2, 2>(2 * k, 2 * (k - 1)) -= s * Eigen::Matrix2d::Identity();
        q.block<2, 2>(2 * (k - 1), 2 * k) -= s * Eigen::Matrix2d::Identity();
      }
    }
    c.segment<2>(0) += s * robot_xz;
  }

  // Coordinate descent: exact minimization over one variable at a time, within its bounds.
  // Converges to the minimum of this convex problem.
  Eigen::VectorXd u(n);
  for (int k = 0; k < horizon; ++k) {
    u.segment<2>(2 * k) = robot_xz.cwiseMax(lower).cwiseMin(upper);
  }
  StepPrediction prediction;
  for (prediction.iterations = 1; prediction.iterations <= kMaxIterations; ++prediction.iterations) {
    double largest_change = 0.0;
    for (int i = 0; i < n; ++i) {
      if (q(i, i) <= 0.0) {
        continue;  // this input does not affect the cost
      }
      const double unconstrained = (c(i) - q.row(i).dot(u) + q(i, i) * u(i)) / q(i, i);
      const double value = std::clamp(unconstrained, lower(i % 2), upper(i % 2));
      largest_change = std::max(largest_change, std::abs(value - u(i)));
      u(i) = value;
    }
    if (largest_change < kTolerance) {
      break;
    }
  }

  // Prediction with the solution
  for (int k = 0; k < horizon; ++k) {
    const Vector2 uk = u.segment<2>(2 * k);
    const Vector3 robot_change(uk.x() - robot_xz.x(), (k + 1) * insertion_step, uk.y() - robot_xz.y());
    prediction.robot.push_back(uk);
    prediction.tip.push_back(tip + jacobian * robot_change);
  }
  const Vector5 final_error = prediction.tip.back() - goal;
  prediction.expected_final_error = Vector4(final_error(0), final_error(2), final_error(3), final_error(4));
  return prediction;
}

}  // namespace trajcontrol_cpp
