#include <gtest/gtest.h>

#include "reference_data.hpp"
#include "trajcontrol_cpp/jacobian_estimator.hpp"

using namespace trajcontrol_cpp;

TEST(JacobianEstimator, LoadsCsv)
{
  const Jacobian j = loadJacobianCsv(JACOBIAN_INITIAL_CSV);
  EXPECT_NEAR(j(0, 0), -1.511229017846247302e-01, 1e-15);
  EXPECT_NEAR(j(4, 2), -1.069084685929871589e-03, 1e-15);
  EXPECT_THROW(loadJacobianCsv("/nonexistent.csv"), std::runtime_error);
}

TEST(JacobianEstimator, MatchesPythonEstimator)
{
  JacobianEstimator estimator(loadJacobianCsv(JACOBIAN_INITIAL_CSV), 0.65);
  for (const auto & row : reference::kSteps) {
    const Vector3 robot(row[0], row[1], row[2]);
    Vector5 tip;
    tip << row[3], row[4], row[5], row[6], row[7];
    const Jacobian & j = estimator.update(robot, tip);
    for (int i = 0; i < 15; ++i) {
      EXPECT_NEAR(j(i / 3, i % 3), row[8 + i], 1e-9) << "element " << i;
    }
  }
}

TEST(JacobianEstimator, FirstUpdateKeepsInitialAndResetRestoresIt)
{
  const Jacobian initial = loadJacobianCsv(JACOBIAN_INITIAL_CSV);
  JacobianEstimator estimator(initial, 0.65);
  Vector5 tip = Vector5::Constant(1.0);
  EXPECT_TRUE(estimator.update(Vector3(1, 2, 3), tip).isApprox(initial));
  tip(0) += 1.0;
  EXPECT_FALSE(estimator.update(Vector3(2, 2, 3), tip).isApprox(initial));
  estimator.reset();
  EXPECT_TRUE(estimator.jacobian().isApprox(initial));
}
