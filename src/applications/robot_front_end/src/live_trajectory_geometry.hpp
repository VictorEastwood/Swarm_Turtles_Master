#pragma once

#include <QPointF>
#include <QTransform>

#include <cmath>
#include <optional>

namespace live_trajectory
{
struct WorldPoint
{
  QPointF xy;
  bool operator!=(const WorldPoint & other) const {return xy != other.xy;}
};

struct DisplayPose
{
  WorldPoint position;
  double yaw{0.0};
};

template<class PositionT, class QuaternionT>
std::optional<DisplayPose> read_pose(const PositionT & p, const QuaternionT & q)
{
  const double magnitude = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
    !std::isfinite(magnitude) || magnitude < 1e-9) {return std::nullopt;}
  const double x = q.x / magnitude, y = q.y / magnitude;
  const double z = q.z / magnitude, w = q.w / magnitude;
  return DisplayPose{{QPointF(p.x, p.y)},
    std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))};
}

class Alignment
{
public:
  explicit Alignment(const DisplayPose & pose)
  {
    transform_.translate(pose.position.xy.x(), pose.position.xy.y());
    transform_.rotateRadians(pose.yaw);
  }

  WorldPoint map(const WorldPoint & point) const {return {transform_.map(point.xy)};}

private:
  QTransform transform_;
};

inline WorldPoint interpolate(const WorldPoint & a, const WorldPoint & b, double fraction)
{
  return {a.xy + (b.xy - a.xy) * fraction};
}

inline double separation(const WorldPoint & a, const WorldPoint & b)
{
  const auto delta = a.xy - b.xy;
  return std::hypot(delta.x(), delta.y());
}
}  // namespace live_trajectory
