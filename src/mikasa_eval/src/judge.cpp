#include "mikasa_eval/judge.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace mikasa_eval
{

namespace
{

constexpr double kRadToDeg = 180.0 / M_PI;

std::string num(double value, int precision = 3)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(precision) << value;
  return out.str();
}

}  // namespace

double beamTilt(const Eigen::Quaterniond & orientation)
{
  const Eigen::Vector3d axis = orientation * Eigen::Vector3d::UnitY();
  return std::asin(std::clamp(std::abs(axis.z()), 0.0, 1.0));
}

Judge::Judge(const Rules & rules, const Scene & scene)
: rules_(rules), scene_(scene)
{
}

void Judge::setPhase(const std::string & phase, double t)
{
  if (finished_ || phase == phase_) {
    return;
  }
  phase_ = phase;
  event(t, "phase " + phase);
  if (phase == "takeoff" && !takeoff_time_) {
    takeoff_time_ = t;
  } else if (phase == "approach" && !start_time_) {
    start_time_ = t;
  } else if (phase == "place" && carrying()) {
    carry_ = Carry::Over;
  } else if (phase == "done") {
    finish(t, "drones landed");
  } else if (phase == "hold") {
    finish(t, "planner gave up");
  }
}

void Judge::setPad(const std::string & pad, double t)
{
  if (pad == pad_ || scene_.pads.count(pad) == 0) {
    return;
  }
  pad_ = pad;
  event(t, "target pad " + pad);
}

void Judge::setLatch(size_t uav, bool attached, double t)
{
  // the latches also hold the beam at spawn, only the mission counts
  if (!start_time_ || finished_) {
    attached_[uav] = attached;
    return;
  }
  if (attached == attached_[uav]) {
    return;
  }
  attached_[uav] = attached;
  event(t, "uav_" + std::to_string(uav + 1) + (attached ? " latched" : " released"));

  if (attached) {
    relatched_ = relatched_ || release_time_.has_value();
    both_latched_ = both_latched_ || (attached_[0] && attached_[1]);
    return;
  }
  if (phase_ != "release") {
    released_early_ = true;
  }
  if (both_latched_ && !attached_[0] && !attached_[1]) {
    release_time_ = t;
  }
}

void Judge::updateBeam(const BeamState & beam, double t)
{
  now_ = t;
  beam_ = beam;
  tilt_ = beamTilt(beam.orientation);
  if (finished_) {
    return;
  }

  if (carry_ == Carry::Before && both_latched_ && beam.position.z() > rules_.placed_height) {
    carry_ = Carry::Lifted;
    event(t, "beam lifted");
  }

  // the beam is over the hurdle when any part of it is within the hurdle width
  const Eigen::Vector3d axis = beam.orientation * Eigen::Vector3d::UnitY();
  const Eigen::Vector3d side = scene_.beam_half_length * axis;
  const double reach = std::abs(side.x()) + scene_.beam_radius + scene_.hurdle_half_width;
  if (std::abs(beam.position.x() - scene_.hurdle_x) < reach) {
    const double clearance =
      beam.position.z() - std::abs(side.z()) - scene_.beam_radius - scene_.hurdle_height;
    min_hurdle_clearance_ = std::min(min_hurdle_clearance_.value_or(clearance), clearance);
  }
  crossed_hurdle_ = crossed_hurdle_ || (carrying() && beam.position.x() > scene_.hurdle_x + reach);

  if (carrying()) {
    max_carry_tilt_ = std::max(max_carry_tilt_, tilt_);
  }

  if (release_time_ && !settled_ && t - *release_time_ >= rules_.settle_time) {
    settled_ = measure(t);
    event(t, "settled " + num(settled_->error) + " m from the pad");
  }
  const auto begin = takeoff_time_ ? takeoff_time_ : start_time_;
  if (begin && t - *begin > rules_.max_duration) {
    finish(t, "run took too long");
  }
}

void Judge::updateUav(size_t uav, const Eigen::Vector3d & position)
{
  uavs_[uav] = position;
  if (finished_ || !start_time_) {
    return;
  }
  if (uavs_[0] && uavs_[1]) {
    const double distance = (*uavs_[1] - *uavs_[0]).norm();
    min_separation_ = std::min(min_separation_.value_or(distance), distance);
  }
  const bool over_hurdle =
    std::abs(position.x() - scene_.hurdle_x) < scene_.uav_radius + scene_.hurdle_half_width;
  const double floor = over_hurdle ? scene_.hurdle_height : 0.0;
  if (phase_ != "land" && position.z() - scene_.uav_bottom <= floor && !uav_hit_) {
    uav_hit_ = true;
    event(now_, "uav_" + std::to_string(uav + 1) + " hit the " + (over_hurdle ? "hurdle" : "ground"));
  }
}

void Judge::addContact(const std::string & other, double t)
{
  if (finished_) {
    return;
  }
  if (other.find("hurdle") != std::string::npos) {
    if (hurdle_contacts_++ == 0) {
      event(t, "beam touched the hurdle");
    }
  } else if (other.find("ground") != std::string::npos) {
    if (carrying() && ground_contacts_++ == 0) {
      event(t, "beam touched the ground during carry");
    }
  } else if (start_time_ && other.find("uav_") != std::string::npos) {
    if (uav_beam_contacts_++ == 0) {
      event(t, "beam touched " + other);
    }
  }
}

Placement Judge::measure(double t) const
{
  Placement placement;
  placement.time = t;
  if (!beam_ || pad_.empty()) {
    placement.error = placement.height = placement.tilt = INFINITY;
    return placement;
  }
  placement.error = (beam_->position.head<2>() - scene_.pads.at(pad_)).norm();
  placement.height = beam_->position.z();
  placement.tilt = tilt_;
  return placement;
}

bool Judge::placementOk(const std::optional<Placement> & placement) const
{
  return placement && placement->error < rules_.placement_error &&
         placement->height < rules_.placed_height && placement->tilt < rules_.tilt;
}

void Judge::finish(double t, const std::string & reason)
{
  finished_ = true;
  end_reason_ = reason;
  final_ = measure(t);
  event(t, "run ended: " + reason);
}

std::vector<Criterion> Judge::criteria() const
{
  const auto pair = [this](double Placement::* field, double scale) {
      return (settled_ ? num(settled_.value().*field * scale) : std::string("none")) + " settled, " +
             (final_ ? num(final_.value().*field * scale) : std::string("none")) + " final";
    };
  const auto both = [this](double Placement::* field, double limit) {
      return settled_ && final_ && settled_.value().*field < limit && final_.value().*field < limit;
    };

  std::vector<Criterion> list;
  list.push_back({"both_latched", both_latched_, ""});
  list.push_back({"clean_release", release_time_.has_value() && !released_early_ && !relatched_, ""});
  list.push_back({"beam_height", both(&Placement::height, rules_.placed_height), pair(&Placement::height, 1.0) + ", m"});
  list.push_back({"placement_error", both(&Placement::error, rules_.placement_error), pair(&Placement::error, 1.0) + ", m"});
  list.push_back({"tilt", both(&Placement::tilt, rules_.tilt), pair(&Placement::tilt, kRadToDeg) + ", deg"});
  list.push_back({"hurdle_clear", crossed_hurdle_ && hurdle_contacts_ == 0 && min_hurdle_clearance_.value_or(-1.0) > 0.0,
      min_hurdle_clearance_ ? num(*min_hurdle_clearance_) + " m clearance" : "never over the hurdle"});
  list.push_back({"no_ground_contact", carry_ != Carry::Before && ground_contacts_ == 0,
      std::to_string(ground_contacts_) + " contacts in carry"});
  list.push_back({"no_uav_collision",
      min_separation_ && *min_separation_ > rules_.uav_separation && uav_beam_contacts_ == 0 && !uav_hit_,
      min_separation_ ? num(*min_separation_) + " m min separation" : ""});
  return list;
}

bool Judge::passed() const
{
  const auto list = criteria();
  return finished_ && end_reason_ == "drones landed" && placementOk(settled_) && placementOk(final_) &&
         std::all_of(list.begin(), list.end(), [](const Criterion & c) {return c.passed;});
}

std::optional<double> Judge::taskTime() const
{
  if (!start_time_ || !settled_) {
    return std::nullopt;
  }
  return settled_->time - *start_time_;
}

bool Judge::withinTimeLimit() const
{
  const auto time = taskTime();
  return time && *time <= rules_.time_limit;
}

std::vector<std::pair<std::string, double>> Judge::numbers() const
{
  std::vector<std::pair<std::string, double>> out;
  if (const auto time = taskTime()) {
    out.emplace_back("task_time", *time);
    if (takeoff_time_) {
      out.emplace_back("time_from_takeoff", settled_->time - *takeoff_time_);
    }
  }
  out.emplace_back("max_carry_tilt_deg", max_carry_tilt_ * kRadToDeg);
  return out;
}

void Judge::event(double t, const std::string & text)
{
  events_.push_back(num(start_time_ ? t - *start_time_ : 0.0, 2) + " s  " + text);
}

std::vector<std::string> Judge::takeEvents()
{
  std::vector<std::string> out;
  out.swap(events_);
  return out;
}

}  // namespace mikasa_eval
