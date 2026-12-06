// Lateral correction for the next insertion step ("MPC"). No ROS.
#pragma once

#include <vector>

#include "trajcontrol_cpp/types.hpp"

namespace trajcontrol_cpp
{

struct StepControllerOptions
{
  // Weights of the tip error terms: x, z, horizontal angle, vertical angle
  Vector4 weights = Vector4(1.0, 1.0, 3.5, 3.5);
  // Weight of the robot's lateral moves between steps, squared. 0 as in the original trajcontrol
  // (its obj2, which it did not use). With 0, each step of the horizon is independent.
  double smoothness_weight = 0.0;
};

struct StepPrediction
{
  std::vector<Vector2> robot;  // robot x, z for each step of the horizon [mm]
  std::vector<Vector5> tip;    // predicted tip after each step [mm, rad]
  Vector4 expected_final_error = Vector4::Zero();  // last predicted tip - goal: x, z, h, v
  int iterations = 0;
};

// The optimization of controller_mpc.py in the original trajcontrol. Over a horizon of `horizon`
// insertion steps, it chooses the robot's horizontal and vertical position u_k for each step to
// minimize
//   sum_k  w . (y_k - goal)^2   over x, z and the two angles
// where the tip prediction is the linear model
//   y_k = y_(k-1) + J (u_k - u_(k-1), insertion_step, ...)
// starting from the measured tip and the current robot position, with u_k within [lower, upper].
// The model telescopes to y_k = tip + J (u_k - robot_xz, (k+1) insertion_step), so the problem is a
// small convex quadratic program, solved here exactly (to 1e-12 mm) by coordinate descent. The
// original solved it with SciPy's SLSQP.
StepPrediction solveStep(
  const Jacobian & jacobian, const Vector5 & tip, const Vector3 & robot, const Vector5 & goal,
  int horizon, double insertion_step, const Vector2 & lower, const Vector2 & upper,
  const StepControllerOptions & options = StepControllerOptions());

}  // namespace trajcontrol_cpp
