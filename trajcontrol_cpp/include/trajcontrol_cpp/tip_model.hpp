// Needle tip angles. No ROS.
#pragma once

#include <Eigen/Geometry>

#include "trajcontrol_cpp/types.hpp"

namespace trajcontrol_cpp
{

// Horizontal and vertical angle [rad] of the needle tip whose orientation in base_link is q.
// The needle points along the z axis of the tip pose. As get_angles() in trajcontrol's utils.py:
//   horizontal = atan2(v.x, v.y), vertical = atan2(v.z, |(v.x, v.y)|), v = q * (0, 0, 1)
Vector2 tipAngles(const Eigen::Quaterniond & q);

// Tip as the controller uses it: [x, y, z, horizontal angle, vertical angle]
Vector5 tipState(const Vector3 & position, const Eigen::Quaterniond & orientation);

}  // namespace trajcontrol_cpp
