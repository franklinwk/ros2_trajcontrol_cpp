#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "reference_data.hpp"
#include "trajcontrol_cpp/tip_model.hpp"

using trajcontrol_cpp::tipAngles;

TEST(TipModel, MatchesPythonGetAngles)
{
  for (const auto & row : reference::kAngles) {
    const Eigen::Quaterniond q(row[0], row[1], row[2], row[3]);
    const auto angles = tipAngles(q);
    EXPECT_NEAR(angles(0), row[4], 1e-12);
    EXPECT_NEAR(angles(1), row[5], 1e-12);
  }
}

TEST(TipModel, StraightNeedleAlongInsertion)
{
  // A tip whose z axis points along the robot's insertion axis (+y) has zero angles
  const Eigen::Quaterniond along_y(Eigen::AngleAxisd(-M_PI / 2, Eigen::Vector3d::UnitX()));
  const auto angles = tipAngles(along_y);
  EXPECT_NEAR(angles(0), 0.0, 1e-12);
  EXPECT_NEAR(angles(1), 0.0, 1e-12);
}
