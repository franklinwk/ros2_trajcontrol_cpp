#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "trajcontrol_cpp/jacobian_estimator.hpp"
#include "trajcontrol_cpp/step_controller.hpp"

using namespace trajcontrol_cpp;

namespace
{
// The cost as controller_mpc.py's objective computes it, by stepping the model
double objective(const Jacobian & j, const Vector5 & tip, const Vector3 & robot, const Vector5 & goal,
  const std::vector<Vector2> & u, double step)
{
  Vector5 y = tip;
  Vector2 previous(robot.x(), robot.z());
  const Vector4 w(1.0, 1.0, 3.5, 3.5);
  double cost = 0.0;
  for (const auto & uk : u) {
    y = y + j * Vector3(uk.x() - previous.x(), step, uk.y() - previous.y());
    previous = uk;
    const Vector4 e(y(0) - goal(0), y(2) - goal(2), y(3) - goal(3), y(4) - goal(4));
    cost += e.cwiseProduct(e).dot(w);
  }
  return cost;
}
}  // namespace

TEST(StepController, IsTheMinimumWithinTheBounds)
{
  const Jacobian j = loadJacobianCsv(JACOBIAN_INITIAL_CSV);
  Vector5 tip, goal;
  tip << 1.0, 50.0, -2.0, 0.01, -0.02;
  goal << 1.5, 150.0, -1.0, 0.0, 0.0;
  const Vector3 robot(0.0, 40.0, 0.0);
  const Vector2 lower(-6, -6), upper(6, 6);
  const auto prediction = solveStep(j, tip, robot, goal, 8, 10.0, lower, upper);
  const double best = objective(j, tip, robot, goal, prediction.robot, 10.0);
  // No small change of any input within the bounds lowers the cost
  for (size_t k = 0; k < prediction.robot.size(); ++k) {
    for (int axis = 0; axis < 2; ++axis) {
      for (double delta : {-1e-4, 1e-4}) {
        auto u = prediction.robot;
        u[k](axis) = std::clamp(u[k](axis) + delta, lower(axis), upper(axis));
        EXPECT_GE(objective(j, tip, robot, goal, u, 10.0), best - 1e-12);
      }
    }
  }
}

TEST(StepController, StepsAreIndependentWithoutSmoothness)
{
  // Each step of the horizon depends only on its own input, so the first step equals a horizon of 1
  const Jacobian j = loadJacobianCsv(JACOBIAN_INITIAL_CSV);
  Vector5 tip, goal;
  tip << 1.0, 50.0, -2.0, 0.01, -0.02;
  goal << 1.5, 150.0, -1.0, 0.0, 0.0;
  const Vector3 robot(0.0, 40.0, 0.0);
  const auto full = solveStep(j, tip, robot, goal, 8, 10.0, Vector2(-6, -6), Vector2(6, 6));
  const auto single = solveStep(j, tip, robot, goal, 1, 10.0, Vector2(-6, -6), Vector2(6, 6));
  EXPECT_NEAR(full.robot[0].x(), single.robot[0].x(), 1e-9);
  EXPECT_NEAR(full.robot[0].y(), single.robot[0].y(), 1e-9);
}

TEST(StepController, SmoothnessMakesSmallerFirstMoves)
{
  const Jacobian j = loadJacobianCsv(JACOBIAN_INITIAL_CSV);
  Vector5 tip, goal;
  tip << 1.0, 50.0, -2.0, 0.01, -0.02;
  goal << 1.5, 150.0, -1.0, 0.0, 0.0;
  const Vector3 robot(0.0, 40.0, 0.0);
  StepControllerOptions smooth;
  smooth.smoothness_weight = 1.0;
  const auto plain = solveStep(j, tip, robot, goal, 8, 10.0, Vector2(-6, -6), Vector2(6, 6));
  const auto smoothed = solveStep(j, tip, robot, goal, 8, 10.0, Vector2(-6, -6), Vector2(6, 6), smooth);
  EXPECT_LT((smoothed.robot[0] - Vector2(0, 0)).norm(), (plain.robot[0] - Vector2(0, 0)).norm());
}
