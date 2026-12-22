#include "mikasa_transport/min_jerk.hpp"

#include <algorithm>
#include <cmath>

namespace mikasa_transport
{

Quintic::Quintic(const BoundaryState & start, const BoundaryState & goal, double duration)
: duration_(std::max(duration, 1e-3))
{
  const double T = duration_;
  const double T2 = T * T;
  const double T3 = T2 * T;
  const double T4 = T3 * T;
  const double T5 = T4 * T;

  const double p0 = start.position;
  const double v0 = start.velocity;
  const double a0 = start.acceleration;
  const double p1 = goal.position;
  const double v1 = goal.velocity;
  const double a1 = goal.acceleration;

  c_[0] = p0;
  c_[1] = v0;
  c_[2] = 0.5 * a0;
  c_[3] = (20.0 * (p1 - p0) - (8.0 * v1 + 12.0 * v0) * T - (3.0 * a0 - a1) * T2) / (2.0 * T3);
  c_[4] = (30.0 * (p0 - p1) + (14.0 * v1 + 16.0 * v0) * T + (3.0 * a0 - 2.0 * a1) * T2) / (2.0 * T4);
  c_[5] = (12.0 * (p1 - p0) - 6.0 * (v1 + v0) * T - (a0 - a1) * T2) / (2.0 * T5);
}

double Quintic::clampTime(double t) const
{
  return std::clamp(t, 0.0, duration_);
}

double Quintic::position(double t) const
{
  t = clampTime(t);
  return c_[0] + t * (c_[1] + t * (c_[2] + t * (c_[3] + t * (c_[4] + t * c_[5]))));
}

double Quintic::velocity(double t) const
{
  if (t >= duration_) {
    return 0.0;
  }
  t = clampTime(t);
  return c_[1] + t * (2.0 * c_[2] + t * (3.0 * c_[3] + t * (4.0 * c_[4] + t * 5.0 * c_[5])));
}

double Quintic::acceleration(double t) const
{
  if (t >= duration_) {
    return 0.0;
  }
  t = clampTime(t);
  return 2.0 * c_[2] + t * (6.0 * c_[3] + t * (12.0 * c_[4] + t * 20.0 * c_[5]));
}

FormationSegment::FormationSegment(
  const FormationPose & start, const FormationRate & start_rate,
  const FormationPose & goal, double duration)
: duration_(std::max(duration, 1e-3))
{
  for (int i = 0; i < 3; ++i) {
    axes_[i] = Quintic(
      {start.center[i], start_rate.center[i], 0.0}, {goal.center[i], 0.0, 0.0}, duration_);
  }
  const double goal_yaw = start.yaw + wrapAngle(goal.yaw - start.yaw);
  axes_[3] = Quintic({start.yaw, start_rate.yaw, 0.0}, {goal_yaw, 0.0, 0.0}, duration_);
}

FormationPose FormationSegment::pose(double t) const
{
  FormationPose out;
  for (int i = 0; i < 3; ++i) {
    out.center[i] = axes_[i].position(t);
  }
  out.yaw = axes_[3].position(t);
  return out;
}

FormationRate FormationSegment::rate(double t) const
{
  FormationRate out;
  for (int i = 0; i < 3; ++i) {
    out.center[i] = axes_[i].velocity(t);
  }
  out.yaw = axes_[3].velocity(t);
  return out;
}

double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace mikasa_transport
