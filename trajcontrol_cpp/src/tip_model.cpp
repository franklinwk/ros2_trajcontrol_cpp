#include "trajcontrol_cpp/tip_model.hpp"

#include <cmath>

namespace trajcontrol_cpp
{

Vector2 tipAngles(const Eigen::Quaterniond & q)
{
  const Vector3 v = q * Vector3::UnitZ();  // needle direction
  const double horizontal = std::atan2(v.x(), v.y());
  const double vertical = std::atan2(v.z(), std::hypot(v.x(), v.y()));
  return Vector2(horizontal, vertical);
}

Vector5 tipState(const Vector3 & position, const Eigen::Quaterniond & orientation)
{
  const Vector2 angles = tipAngles(orientation);
  Vector5 tip;
  tip << position, angles;
  return tip;
}

}  // namespace trajcontrol_cpp
