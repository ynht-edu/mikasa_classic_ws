#pragma once

#include <array>

#include <Eigen/Dense>

namespace mikasa_transport
{

struct BoundaryState
{
  double position{0.0};
  double velocity{0.0};
  double acceleration{0.0};
};

class Quintic
{
public:
  Quintic() = default;
  Quintic(const BoundaryState & start, const BoundaryState & goal, double duration);

  double position(double t) const;
  double velocity(double t) const;
  double acceleration(double t) const;
  double duration() const { return duration_; }

private:
  double clampTime(double t) const;

  std::array<double, 6> c_{};
  double duration_{1.0};
};

struct FormationPose
{
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  double yaw{0.0};
};

struct FormationRate
{
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  double yaw{0.0};
};

class FormationSegment
{
public:
  FormationSegment() = default;
  FormationSegment(
    const FormationPose & start, const FormationRate & start_rate,
    const FormationPose & goal, double duration);

  FormationPose pose(double t) const;
  FormationRate rate(double t) const;
  double duration() const { return duration_; }

private:
  std::array<Quintic, 4> axes_;
  double duration_{1.0};
};

double wrapAngle(double angle);

}  // namespace mikasa_transport
