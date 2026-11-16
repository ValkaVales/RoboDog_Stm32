#pragma once

#include "legs_group.h"

using namespace zygo;


// One move of all active legs in JOINT space: every leg goes from the pose it is commanded to right now to its own target pose,
// all of them together. The profile is the quintic smoothstep - zero velocity and zero acceleration at both ends -
// and the joint with the longest way peaks at the given speed.
//
// For the moves that have no business in foot space: to and from the straight leg (the edge of the reach, see straight_legs.h)
// and the bench sweeps of single joints (TestMotors/joint_sweep_test.h).
class LegsJointRamp
{
private:
  phys::JointAngles from_q[LEGS_COUNT];
  phys::JointAngles to_q  [LEGS_COUNT];

  double start_s    = 0.0;
  double duration_s = 0.0;
  bool   running    = false;

public:
  // targets[i] is read only for an active leg. Starts from the COMMANDED poses, so a move can be turned around half-way without a jump.
  // False (and nothing changes) if an active leg has not been commanded yet.
  bool begin( LegsArray const& legs, phys::JointAngles const targets[LEGS_COUNT], Real peak_speed_deg_s, double time );

  // Sends the poses of this moment to the legs; the last call sends the targets themselves. False = a leg refused its command.
  bool update( LegsArray const& legs, double time );

  bool   isRunning() const { return running; }
  double duration () const { return duration_s; }
};
