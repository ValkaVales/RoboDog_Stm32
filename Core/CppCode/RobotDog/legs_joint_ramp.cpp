#include "legs_joint_ramp.h"
#include "dog_platform.h"
#include <zygo/math/common/consts.h>
#include <algorithm>
#include <cmath>


static const double RAMP_MIN_S = 0.4; // however short the way


bool LegsJointRamp::begin( LegsArray const& legs, phys::JointAngles const targets[LEGS_COUNT], Real peak_speed_deg_s, double time )
{
  if ( !std::isfinite( peak_speed_deg_s ) || peak_speed_deg_s <= 0.0f )
  {
    DOG_LOG_ERR( "LegsJointRamp: bad speed %0.2f deg/s", peak_speed_deg_s );
    return false;
  }

  phys::JointAngles start[LEGS_COUNT];
  Real max_delta_rad = 0.0f;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    if ( !leg->motors().lastCommandedJointAnglesRad( start[i] ) )
    {
      DOG_LOG_ERR( "LegsJointRamp: leg %s has not been commanded yet", leg->name() );
      return false;
    }

    max_delta_rad = std::max( { max_delta_rad,
                                (Real)std::fabs( targets[i].q0 - start[i].q0 ),
                                (Real)std::fabs( targets[i].q1 - start[i].q1 ),
                                (Real)std::fabs( targets[i].q2 - start[i].q2 ) } );
  }

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    from_q[i] = start[i];
    to_q[i]   = targets[i];
  }

  // The derivative of the quintic smoothstep peaks at 1.875.
  start_s    = time;
  duration_s = std::max( RAMP_MIN_S, 1.875 * RAD2DEG( max_delta_rad ) / peak_speed_deg_s );
  running    = true;
  return true;
}

bool LegsJointRamp::update( LegsArray const& legs, double time )
{
  if ( !running )
    return true;

  double t = ( time - start_s ) / duration_s;
  t = std::min( 1.0, std::max( 0.0, t ) );

  const double k = t * t * t * ( 10.0 + t * ( -15.0 + 6.0 * t ) );

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    phys::JointAngles q = to_q[i]; // at the end: the target itself, not the end of a rounded sum

    if ( t < 1.0 )
    {
      q.q0 = from_q[i].q0 + ( to_q[i].q0 - from_q[i].q0 ) * k;
      q.q1 = from_q[i].q1 + ( to_q[i].q1 - from_q[i].q1 ) * k;
      q.q2 = from_q[i].q2 + ( to_q[i].q2 - from_q[i].q2 ) * k;
    }

    if ( !leg->setJointAnglesRad( q ) )
    {
      DOG_LOG_ERR( "LegsJointRamp: could not command leg %s", leg->name() );
      return false;
    }
  }

  if ( t >= 1.0 )
    running = false;

  return true;
}
