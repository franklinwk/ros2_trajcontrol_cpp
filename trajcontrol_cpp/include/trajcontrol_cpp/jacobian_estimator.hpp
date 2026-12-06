// Needle Jacobian estimator. No ROS.
#pragma once

#include <string>

#include "trajcontrol_cpp/types.hpp"

namespace trajcontrol_cpp
{

// Estimates how the needle tip moves when the robot moves: tip change = J * robot change.
// Broyden-style update, as estimator.py in the original trajcontrol:
//   J += alpha * ((dZ - J dX) / (dX' dX + 1e-9)) dX'
// with X the robot position and Z the tip, and dX, dZ their changes since the previous update.
class JacobianEstimator
{
public:
  JacobianEstimator(const Jacobian & initial, double alpha);

  // Updates J with the current robot position [mm] and tip [mm, rad], and returns it. The first
  // update only stores them (no change yet).
  const Jacobian & update(const Vector3 & robot, const Vector5 & tip);

  // Back to the initial Jacobian, with no previous measurement
  void reset();

  const Jacobian & jacobian() const {return jacobian_;}

private:
  Jacobian initial_;
  Jacobian jacobian_;
  double alpha_;
  bool has_previous_ = false;
  Vector3 previous_robot_ = Vector3::Zero();
  Vector5 previous_tip_ = Vector5::Zero();
};

// Reads a 5 x 3 Jacobian from a CSV file (5 lines of 3 comma-separated numbers), as
// trajcontrol's files/jacobian.csv. Throws std::runtime_error if it cannot.
Jacobian loadJacobianCsv(const std::string & path);

}  // namespace trajcontrol_cpp
