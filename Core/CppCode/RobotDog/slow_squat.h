#pragma once

#include "legs_group.h"
#include <zygo/math/vector/vec3.h>

using namespace zygo;


struct SlowSquatParams
{
  // Top of the squat, in the local frame of every leg (m). RobotDog::init() leaves the robot standing exactly here.
  Vector3 stand_pos;

  // How far the feet come up toward the body at the bottom (m). The body goes down by the same amount.
  Real depth_m;

  // One full down-and-up cycle (s). Kept slow on purpose: this is a load test, not a dynamic move.
  Real period_s;

  // 0 = until power-off. Otherwise the robot goes back to stand_pos and holds it after that many cycles.
  int cycles;

  SlowSquatParams();
};


// Slow, smooth squats on all active legs at once - to see how the joints carry the weight of the real robot.
//
//   z(t) = stand.z + depth * (1 - cos(2*pi*t / period)) / 2
//
// starts and ends every cycle at the stand pose with zero velocity, and is deepest at half a period.
// Once per cycle it logs, for every leg, the largest distance between the commanded and the measured foot point:
// a joint that cannot hold the load shows up there as sag at the bottom.
class SlowSquatController
{
private:
  LegsArray legs;

  SlowSquatParams params;

  bool   active       = false;
  double start_time_s = 0.0;
  int    cycle_index  = 0;
  bool   bottom_passed_in_cycle = false;
  bool   bottom_event = false;

  Vector3 last_target;                       // sent on the previous tick: what the measured feet are compared against
  bool    has_last_target = false;
  Real    max_foot_error_m[LEGS_COUNT] = {};

public:
  SlowSquatController(
      RobotDog_Leg& leg_fl
    , RobotDog_Leg& leg_fr
    , RobotDog_Leg& leg_rl
    , RobotDog_Leg& leg_rr
  );

  bool startSquat( SlowSquatParams const& params, double time );

  // false = could not command the legs; the caller disarms.
  bool update( double time );

  bool isActive() const { return active; }

  // True once per cycle, on the first tick past the deepest point - where the joints carry the most.
  bool takeBottomEvent();

private:
  void trackFootErrors();
  void logCycleAndReset( int finished_cycle );
};
