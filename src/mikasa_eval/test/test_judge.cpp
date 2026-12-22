#include <gtest/gtest.h>

#include "mikasa_eval/judge.hpp"

using mikasa_eval::BeamState;
using mikasa_eval::Judge;
using mikasa_eval::Rules;
using mikasa_eval::Scene;

namespace
{

Scene scene()
{
  Scene s;
  s.pads["blue"] = {1.4, -0.9};
  s.pads["red"] = {1.4, 0.9};
  return s;
}

BeamState beam(double x, double y, double z, double tilt = 0.0)
{
  BeamState b;
  b.position = {x, y, z};
  b.orientation = Eigen::AngleAxisd(tilt, Eigen::Vector3d::UnitX());
  return b;
}

struct Flight
{
  double cruise_z{0.6};
  double final_x{1.4};
  double final_y{-0.9};
  double final_tilt{0.0};
  double duration{20.0};
  double separation{1.2};
  std::string contact;
  bool second_latches{true};
  double landed_x{1.4};
};

Judge fly(const Flight & run)
{
  Judge j(Rules{}, scene());
  j.setLatch(0, true, 0.0);
  j.setLatch(0, false, 1.0);
  j.setPad("blue", 1.0);
  j.setPhase("takeoff", 2.0);
  j.setPhase("approach", 5.0);
  j.updateUav(0, {-1.2, -run.separation / 2, 1.0});
  j.updateUav(1, {-1.2, run.separation / 2, 1.0});
  j.updateBeam(beam(-1.2, 0.0, 0.028), 6.0);
  j.addContact("ground::link::collision", 6.0);
  j.setPhase("latch", 7.0);
  j.setLatch(0, true, 7.0);
  if (run.second_latches) {
    j.setLatch(1, true, 7.1);
  }
  j.setPhase("lift", 8.0);
  j.updateBeam(beam(-1.2, 0.0, run.cruise_z), 9.0);
  j.setPhase("transport", 10.0);
  j.updateBeam(beam(0.0, 0.0, run.cruise_z), 11.0);
  if (!run.contact.empty()) {
    j.addContact(run.contact, 11.0);
  }
  j.updateBeam(beam(1.4, -0.9, run.cruise_z), 12.0);
  j.setPhase("place", 13.0);
  j.addContact("ground::link::collision", 14.0);
  j.setPhase("release", 15.0);
  const double release = 5.0 + run.duration - 0.5;
  j.setLatch(0, false, release);
  j.setLatch(1, false, release);
  j.updateBeam(beam(run.final_x, run.final_y, 0.028, run.final_tilt), release + 0.5);
  j.setPhase("land", release + 3.0);
  j.updateBeam(beam(run.landed_x == 1.4 ? run.final_x : run.landed_x, run.final_y, 0.028, run.final_tilt), release + 5.0);
  j.setPhase("done", release + 6.0);
  return j;
}

bool passed(const Judge & j, const std::string & name)
{
  for (const auto & c : j.criteria()) {
    if (c.name == name) {
      return c.passed;
    }
  }
  ADD_FAILURE() << "no criterion " << name;
  return false;
}

}  // namespace

TEST(Judge, CleanRunPasses)
{
  const auto j = fly({});
  EXPECT_TRUE(j.finished());
  EXPECT_TRUE(j.passed());
  EXPECT_TRUE(j.withinTimeLimit());
  EXPECT_NEAR(*j.taskTime(), 20.0, 1e-9);
}

TEST(Judge, SlowRunPassesTaskButNotTimeLimit)
{
  Flight run;
  run.duration = 25.1;
  const auto j = fly(run);
  EXPECT_TRUE(j.passed());
  EXPECT_FALSE(j.withinTimeLimit());
}

TEST(Judge, PlacementLimit)
{
  Flight run;
  run.final_x = 1.4 + 0.119;
  EXPECT_TRUE(fly(run).passed());
  run.final_x = 1.4 + 0.121;
  const auto j = fly(run);
  EXPECT_FALSE(passed(j, "placement_error"));
  EXPECT_FALSE(j.passed());
}

TEST(Judge, BeamMovedAfterSettlingFails)
{
  Flight run;
  run.landed_x = 1.6;
  EXPECT_FALSE(passed(fly(run), "placement_error"));
}

TEST(Judge, TiltLimit)
{
  Flight run;
  run.final_tilt = 11.0 * M_PI / 180.0;
  EXPECT_FALSE(passed(fly(run), "tilt"));
}

TEST(Judge, HurdleContactOrLowPassFails)
{
  Flight run;
  run.contact = "hurdle::link::collision";
  EXPECT_FALSE(passed(fly(run), "hurdle_clear"));
  run.contact.clear();
  run.cruise_z = 0.27;
  EXPECT_FALSE(passed(fly(run), "hurdle_clear"));
}

TEST(Judge, GroundContactOnlyCountsDuringCarry)
{
  Flight run;
  EXPECT_TRUE(passed(fly(run), "no_ground_contact"));
  run.contact = "ground::link::collision";
  EXPECT_FALSE(passed(fly(run), "no_ground_contact"));
}

TEST(Judge, DronesTooCloseFails)
{
  Flight run;
  run.separation = 0.6;
  EXPECT_FALSE(passed(fly(run), "no_uav_collision"));
}

TEST(Judge, OneLatchFails)
{
  Flight run;
  run.second_latches = false;
  const auto j = fly(run);
  EXPECT_FALSE(passed(j, "both_latched"));
  EXPECT_FALSE(j.passed());
}

TEST(Judge, PromptSwitchChangesTarget)
{
  Judge j(Rules{}, scene());
  j.setPad("blue", 0.0);
  j.setPad("red", 1.0);
  j.setPad("green", 2.0);
  EXPECT_EQ(j.pad(), "red");
}

TEST(Judge, HoldEndsTheRunAsFailed)
{
  Judge j(Rules{}, scene());
  j.setPhase("approach", 0.0);
  j.setPhase("hold", 5.0);
  EXPECT_TRUE(j.finished());
  EXPECT_FALSE(j.passed());
}
