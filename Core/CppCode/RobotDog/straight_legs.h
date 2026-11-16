#pragma once

#include "legs_joint_ramp.h"
#include <zygo/math/vector/vec3.h>

using namespace zygo;


// All active legs with every joint at zero: the legs straight and vertical, each foot right under its hip.
//
// What it is for:
//   - the zeros: in this pose a wrong zero of any joint (the angle addons of robot_wiring.cpp, a belt that skipped a tooth)
//     is visible to the eye and to a ruler between the feet;
//   - weighing the robot (where its centre of mass is): the load goes straight down through the joints, so the drives hold
//     the pose with next to no torque - nothing sags, the feet stand exactly at the corners of the hip rectangle,
//     and nothing heats up however long the weighing takes.
//
// The way there and back is a ramp in JOINT space, from the stand pose and to it. Not in foot space, as every other move of the robot:
// the straight leg is the edge of its reach, where the inverse kinematics has nothing to stand on, and where a foot moving
// at a steady speed means a knee starting at an infinite one. In joint space the edge is just another pose.
// All legs have the same joint angles all the way, so the feet stay under the hips and do not move against each other;
// the body rises by the 20 mm between the stand (-330) and the straight leg (-350).
//
// Leaving: returnToStand(), then wait for isAtStand() - the robot is then exactly where every other mode starts from.
class StraightLegsController
{
private:
  LegsArray legs;

  enum class State : u8 { IDLE, MOVING_TO_STRAIGHT, STRAIGHT, MOVING_TO_STAND, AT_STAND };
  State state = State::IDLE;

  phys::JointAngles stand_q[LEGS_COUNT]; // the stand pose of every leg, where start() found it

  LegsJointRamp ramp; // the move in progress

public:
  StraightLegsController(
      RobotDog_Leg& leg_fl
    , RobotDog_Leg& leg_fr
    , RobotDog_Leg& leg_rl
    , RobotDog_Leg& leg_rr
  );

  // From the stand pose (stand_pos: the same local foot point for every leg, m): starts straightening the legs.
  bool start( Vector3 const& stand_pos, double time );

  // Back to the stand pose / to the straight legs again, from wherever the legs are commanded at this moment.
  bool returnToStand( double time );
  bool straighten   ( double time );

  // false = could not command the legs; the caller stops the robot.
  bool update( double time );

  bool isStraight() const { return state == State::STRAIGHT; }
  bool isAtStand () const { return state == State::AT_STAND; }

private:
  bool beginRamp( bool to_stand, double time );
};
