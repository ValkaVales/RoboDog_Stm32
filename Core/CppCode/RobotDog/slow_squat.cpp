#include "slow_squat.h"
#include "dog_platform.h"
#include <zygo/math/common/consts.h>
#include <cmath>
#include <stdio.h>


SlowSquatParams::SlowSquatParams()
  : stand_pos ( 0.0f, 0.0f, -0.338f ) // RobotDogConfig::startup_stand_foot_m; RobotDog::initSlowSquat() passes that one
  , depth_m   ( 0.040f )
  , period_s  ( 5.0f )
  , cycles    ( 20 )
{
}


SlowSquatController::SlowSquatController(
    RobotDog_Leg& leg_fl
  , RobotDog_Leg& leg_fr
  , RobotDog_Leg& leg_rl
  , RobotDog_Leg& leg_rr
)
  : legs { &leg_fl, &leg_fr, &leg_rl, &leg_rr }
{
}

bool SlowSquatController::startSquat( SlowSquatParams const& p, double time )
{
  if ( activeLegsCount( legs ) == 0 )
  {
    DOG_LOG_ERR( "SlowSquat: there are no active legs" );
    return false;
  }

  if ( !std::isfinite( p.depth_m ) || p.depth_m <= REAL_ZERO || p.depth_m > Real(0.15)
    || !std::isfinite( p.period_s ) || p.period_s < Real(1.0)
    || p.cycles < 0 )
  {
    DOG_LOG_ERR( "SlowSquat: bad params  depth %0.3f m  period %0.2f s  cycles %d", p.depth_m, p.period_s, p.cycles );
    return false;
  }

  // Top and bottom lie on one vertical line under the hip, along which the joint angles change monotonically,
  // so the two ends cover the whole stroke.
  Vector3 bottom = p.stand_pos;
  bottom.z += p.depth_m;

  if ( !allActiveLegsCanReach( legs, p.stand_pos, "SlowSquat top" )
    || !allActiveLegsCanReach( legs, bottom,      "SlowSquat bottom" ) )
    return false;

  params       = p;
  active       = true;
  start_time_s = time;
  cycle_index  = 0;
  bottom_passed_in_cycle = false;
  bottom_event    = false;
  has_last_target = false;

  for ( Real& e : max_foot_error_m )
    e = REAL_ZERO;

  // Peak foot speed of the cosine profile: pi * depth / period.
  DOG_LOG( "SlowSquat: depth %0.0f mm (feet %0.0f -> %0.0f mm), period %0.1f s, peak speed %0.0f mm/s, cycles %d%s",
           p.depth_m * 1000.0f, p.stand_pos.z * 1000.0f, bottom.z * 1000.0f, p.period_s,
           PI * p.depth_m / p.period_s * 1000.0f, p.cycles, (p.cycles == 0) ? " (until power-off)" : "" );
  return true;
}

bool SlowSquatController::takeBottomEvent()
{
  const bool e = bottom_event;
  bottom_event = false;
  return e;
}

void SlowSquatController::trackFootErrors()
{
  if ( !has_last_target )
    return;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !legs[i]->isActive() )
      continue;

    Vector3 foot;
    if ( !legs[i]->readFootPosition( foot ) )
      continue; // stale feedback: the next move command fails on it and the robot is disarmed anyway

    const Real error = foot.distTo( last_target );
    if ( error > max_foot_error_m[i] )
      max_foot_error_m[i] = error;
  }
}

void SlowSquatController::logCycleAndReset( int finished_cycle )
{
  DOG_ASSERT( LEGS_COUNT == 4 );

  char text[LEGS_COUNT][16];
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( legs[i]->isActive() )
      snprintf( text[i], sizeof(text[i]), "%0.1f", max_foot_error_m[i] * 1000.0f );
    else
      snprintf( text[i], sizeof(text[i]), "-" );

    max_foot_error_m[i] = REAL_ZERO;
  }

  DOG_LOG( "SlowSquat cycle %d: max foot error, mm   %s %s   %s %s   %s %s   %s %s",
           finished_cycle + 1,
           legs[0]->name(), text[0], legs[1]->name(), text[1], legs[2]->name(), text[2], legs[3]->name(), text[3] );
}

bool SlowSquatController::update( double time )
{
  if ( !active )
    return true; // finished: the stand target stays in the drives (and is refreshed by the keepalive)

  trackFootErrors();

  const double t     = time - start_time_s;
  const int    cycle = static_cast<int>( t / params.period_s );

  if ( cycle != cycle_index )
  {
    logCycleAndReset( cycle_index );
    cycle_index            = cycle;
    bottom_passed_in_cycle = false;
  }

  if ( params.cycles > 0 && cycle >= params.cycles )
  {
    active = false;

    if ( !moveAllActiveLegsTo( legs, params.stand_pos ) )
      return false;

    DOG_LOG( "SlowSquat: %d cycles done, holding the stand pose", params.cycles );
    return true;
  }

  // 0 at the top, 1 at the bottom, zero velocity at both.
  const double phase = t / params.period_s - cycle;
  const Real   s     = static_cast<Real>( 0.5 * ( 1.0 - std::cos( 2.0 * PI * phase ) ) );

  if ( !bottom_passed_in_cycle && phase >= 0.5 )
  {
    bottom_passed_in_cycle = true;
    bottom_event           = true;
  }

  Vector3 target = params.stand_pos;
  target.z += params.depth_m * s;

  if ( !moveAllActiveLegsTo( legs, target ) )
  {
    DOG_LOG_ERR( "SlowSquat: could not command the legs at z = %0.1f mm", target.z * 1000.0f );
    return false;
  }

  last_target     = target;
  has_last_target = true;
  return true;
}
