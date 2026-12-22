#pragma once

#include <array>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

namespace mikasa_eval
{

struct Rules
{
  double placement_error{0.12};
  double placed_height{0.12};
  double tilt{0.1745};
  double uav_separation{0.67};
  double settle_time{0.5};
  double time_limit{25.0};
  double max_duration{180.0};
};

struct Scene
{
  double beam_half_length{0.6};
  double beam_radius{0.028};
  double uav_radius{0.235};
  double uav_bottom{0.195};
  double hurdle_x{0.0};
  double hurdle_half_width{0.03};
  double hurdle_height{0.25};
  std::map<std::string, Eigen::Vector2d> pads;
};

struct BeamState
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
};

struct Placement
{
  double time{0.0};
  double error{0.0};
  double height{0.0};
  double tilt{0.0};
};

struct Criterion
{
  std::string name;
  bool passed{false};
  std::string detail;
};

double beamTilt(const Eigen::Quaterniond & orientation);

// scores one run from ground truth, times are in seconds of sim time
class Judge
{
public:
  Judge(const Rules & rules, const Scene & scene);

  void setPhase(const std::string & phase, double t);
  void setPad(const std::string & pad, double t);
  void setLatch(size_t uav, bool attached, double t);
  void updateBeam(const BeamState & beam, double t);
  void updateUav(size_t uav, const Eigen::Vector3d & position);
  void addContact(const std::string & other, double t);

  bool finished() const {return finished_;}
  bool passed() const;
  std::vector<Criterion> criteria() const;
  std::optional<double> taskTime() const;
  bool withinTimeLimit() const;

  const std::string & phase() const {return phase_;}
  const std::string & pad() const {return pad_;}
  double tiltNow() const {return tilt_;}
  std::vector<std::pair<std::string, double>> numbers() const;
  std::vector<std::string> takeEvents();

private:
  enum class Carry { Before, Lifted, Over };

  bool carrying() const {return carry_ == Carry::Lifted;}
  Placement measure(double t) const;
  bool placementOk(const std::optional<Placement> & placement) const;
  void event(double t, const std::string & text);
  void finish(double t, const std::string & reason);

  Rules rules_;
  Scene scene_;

  std::string phase_;
  std::string pad_;
  bool finished_{false};
  std::string end_reason_;

  std::array<bool, 2> attached_{};
  std::array<std::optional<Eigen::Vector3d>, 2> uavs_;
  std::optional<BeamState> beam_;
  double tilt_{0.0};
  Carry carry_{Carry::Before};

  bool both_latched_{false};
  bool released_early_{false};
  bool relatched_{false};
  std::optional<double> start_time_;
  std::optional<double> takeoff_time_;
  std::optional<double> release_time_;
  std::optional<Placement> settled_;
  std::optional<Placement> final_;

  int hurdle_contacts_{0};
  int ground_contacts_{0};
  int uav_beam_contacts_{0};
  bool uav_hit_{false};
  bool crossed_hurdle_{false};
  double max_carry_tilt_{0.0};
  std::optional<double> min_hurdle_clearance_;
  std::optional<double> min_separation_;
  double now_{0.0};
  std::vector<std::string> events_;
};

}  // namespace mikasa_eval
