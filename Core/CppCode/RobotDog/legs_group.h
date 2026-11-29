#pragma once

#include "robot_dog_leg.h"
#include "dog_consts.h"
#include <array>

using namespace zygo;


// Operations on the whole set of legs, shared by the multi-leg controllers (SimpleJumpController, SlowSquatController).
using LegsArray = std::array<RobotDog_Leg*, LEGS_COUNT>;


inline int activeLegsCount( LegsArray const& legs )
{
  int count = 0;

  for ( RobotDog_Leg const* leg : legs )
    if ( leg->isActive() )
      ++count;

  return count;
}

// Sends the same local foot target to every active leg.
// All IK is solved first: if one active leg has stale feedback or no solution, NO leg gets a new command,
// so the robot is never left with only part of its legs moved.
inline bool moveAllActiveLegsTo( LegsArray const& legs, Vector3 const& target )
{
  std::array<phys::JointAngles, LEGS_COUNT> joint_targets;
  std::array<bool, LEGS_COUNT> active = {};

  bool has_active_legs = false;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    active[i] = true;
    has_active_legs = true;

    if ( !leg->calcJointAnglesForFootTarget( target, joint_targets[i] ) )
      return false;
  }

  if ( !has_active_legs )
    return false;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( active[i] && !legs[i]->setJointAnglesRad( joint_targets[i] ) )
    {
      DOG_LOG_ERR( "setJointAnglesRad() for leg %s FAILED", legs[i]->name() );
      return false;
    }
  }

  return true;
}

// True if every active leg reaches 'target' on its own knee branch inside its joint limits.
// Logs the first leg that cannot, prefixed with 'what'. Pure math - nothing is sent to the motors.
inline bool allActiveLegsCanReach( LegsArray const& legs, Vector3 const& target, char const* what )
{
  const phys::JointAngles seed = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 ); // the knee branch is fixed by the kinematics config anyway

  for ( RobotDog_Leg const* leg : legs )
  {
    if ( !leg->isActive() )
      continue;

    phys::JointAngles q;
    if ( !leg->kinematics().inverse( target, seed, q ) )
    {
      DOG_LOG_ERR( "%s: %s out of reach - target (%0.1f, %0.1f, %0.1f) mm, on its knee branch within the joint limits",
                   what, leg->name(), target.x * 1000.0f, target.y * 1000.0f, target.z * 1000.0f );
      return false;
    }
  }

  return true;
}
