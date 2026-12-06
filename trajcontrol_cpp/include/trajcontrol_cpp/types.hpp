// Types shared by the trajcontrol_cpp libraries. No ROS.
//
// Conventions, as in the original Python trajcontrol:
//   - Robot ("stage") positions are the needle guide in the robot's base_link frame, in mm:
//     x = horizontal, y = insertion, z = vertical.
//   - A tip is [x, y, z, horizontal angle, vertical angle] in base_link, in mm and rad.
#pragma once

#include <Eigen/Dense>

namespace trajcontrol_cpp
{

using Vector2 = Eigen::Vector2d;
using Vector3 = Eigen::Vector3d;
using Vector4 = Eigen::Vector4d;
using Vector5 = Eigen::Matrix<double, 5, 1>;
using Jacobian = Eigen::Matrix<double, 5, 3>;  // tip [x, y, z, h, v] per robot [x, y, z]

}  // namespace trajcontrol_cpp
