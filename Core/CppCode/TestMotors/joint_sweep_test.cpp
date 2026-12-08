#include "joint_sweep_test.h"
#include "Motor/ODrive/motor_state.h"
#include <Dbg/dbg.h>
#include <zygo/math/common/consts.h>
#include <algorithm>
#include <cmath>
#include <stdio.h>


static const u32 TICK_MS = 2; // the same pace as the robot's control loop

static char const* const JOINT_NAMES[3] = { "abduction", "hip", "knee" };


static double& jointOf( phys::JointAngles& q, int joint )
{
  return joint == 0 ? q.q0 : joint == 1 ? q.q1 : q.q2;
}

static phys::JointLimits const& limitsOf( RobotDog_Leg const& leg, int joint )
{
  LegKinematics const& kin = leg.kinematics();
  return joint == 0 ? kin.limits0() : joint == 1 ? kin.limits1() : kin.limits2();
}


JointSweepTest::JointSweepTest( RobotDog& robot, OperatorUI& ui, JointSweepParams const& params )
  : robot  ( robot )
  , ui     ( ui )
  , params ( params )
  , legs   { &robot.legFL(), &robot.legFR(), &robot.legRL(), &robot.legRR() }
{
}

// The causes are short on purpose: the status line shows "FAULT " + the cause, 29 characters in all.
bool JointSweepTest::abort( char const* why )
{
  robot.abortNow( why );
  return false;
}

// Everything the control loop would be doing meanwhile, minus the control: this test commands the legs itself.
bool JointSweepTest::serviceTick()
{
  HAL_Delay( TICK_MS );

  takeAllMotorsSnapshot();
  const u32 now = HAL_GetTick();

  for ( RobotDog_Leg* leg : legs )
    if ( !leg->motors().checkRuntimeHealth( now ) )
      return abort( "sweep: drive health" );

  // A joint that has stopped following: it is pushing against something, harder with every step of the ramp.
  bool blocked = false;
  RobotDog_Leg const* blocked_leg = nullptr;
  double blocked_by_deg = 0.0;

  for ( RobotDog_Leg* leg : legs )
  {
    if ( !leg->isActive() )
      continue;

    phys::JointAngles commanded, actual;
    if ( !leg->motors().lastCommandedJointAnglesRad( commanded ) )
      continue;

    if ( !leg->motors().readJointAnglesRad( actual ) )
      return abort( "sweep: no joint angles" );

    const double worst = std::max( { std::fabs( actual.q0 - commanded.q0 ), std::fabs( actual.q1 - commanded.q1 ), std::fabs( actual.q2 - commanded.q2 ) } );
    if ( RAD2DEG( worst ) > params.blocked_error_deg )
    {
      blocked = true;

      if ( RAD2DEG( worst ) > blocked_by_deg )
      {
        blocked_by_deg = RAD2DEG( worst );
        blocked_leg    = leg;
      }
    }
  }

  if ( !blocked )
    blocked_since_ms = 0;
  else if ( blocked_since_ms == 0 )
    blocked_since_ms = now ? now : 1;
  else if ( now - blocked_since_ms >= params.blocked_ms )
  {
    logErr( "JointSweep: leg %s is %0.1f deg from its command for %lu ms", blocked_leg->name(), blocked_by_deg, (unsigned long)( now - blocked_since_ms ) );
    return abort( "sweep: joint blocked" );
  }

  // The screen keeps drawing the errors; the buttons are polled in there too.
  ui.update( now );
  if ( ui.takeStopRequest() )
    return abort( "sweep: stop buttons" );

  return true;
}

bool JointSweepTest::moveAll( phys::JointAngles const targets[LEGS_COUNT] )
{
  if ( !ramp.begin( legs, targets, params.speed_deg_s, seconds() ) )
    return abort( "sweep: move refused" );

  while ( ramp.isRunning() )
  {
    if ( !ramp.update( legs, seconds() ) )
      return abort( "sweep: command refused" );

    if ( !serviceTick() )
      return false;
  }

  return true;
}

bool JointSweepTest::pause( u32 ms )
{
  const u32 t0 = HAL_GetTick();

  while ( HAL_GetTick() - t0 < ms )
  {
    // Nothing moves, so nothing sends targets: this is what keeps them fresh (and delivers one the TX FIFO had no room for).
    for ( RobotDog_Leg* leg : legs )
      if ( !leg->motors().keepTargetsAlive() )
        return abort( "sweep: keepalive failed" );

    if ( !serviceTick() )
      return false;
  }

  return true;
}

// One line: where every enabled leg was told to be and how far from it the joint is.
void JointSweepTest::report( int joint, char const* where ) const
{
  char text[LEGS_COUNT][24];

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    phys::JointAngles commanded, actual;

    if ( legs[i]->isActive()
      && legs[i]->motors().lastCommandedJointAnglesRad( commanded )
      && legs[i]->motors().readJointAnglesRad( actual ) )
    {
      snprintf( text[i], sizeof(text[i]), "%+0.1f (%+0.2f)", RAD2DEG( jointOf( commanded, joint ) ), RAD2DEG( jointOf( actual, joint ) - jointOf( commanded, joint ) ) );
    }
    else
      snprintf( text[i], sizeof(text[i]), "-" );
  }

  logg( "JointSweep: %-9s %-5s target deg (error):  FL %s   FR %s   RL %s   RR %s", JOINT_NAMES[joint], where, text[0], text[1], text[2], text[3] );
}

bool JointSweepTest::sweepJoint( int joint )
{
  const phys::JointAngles zero_q = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 );

  phys::JointAngles low[LEGS_COUNT], high[LEGS_COUNT], zero[LEGS_COUNT];

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    low[i] = high[i] = zero[i] = zero_q;

    if ( !legs[i]->isActive() )
      continue;

    phys::JointLimits const& lim = limitsOf( *legs[i], joint );

    double lo = RAD2DEG( lim.min_angle_rad ) + params.margin_deg;
    double hi = RAD2DEG( lim.max_angle_rad ) - params.margin_deg;

    if ( joint == 0 && params.abduction_max_deg > 0.0f )
    {
      lo = std::max( lo, -(double)params.abduction_max_deg );
      hi = std::min( hi,  (double)params.abduction_max_deg );
    }

    // A range that does not reach past zero on some side (or a margin wider than the range): that end stays at zero.
    jointOf( low [i], joint ) = DEG2RAD( std::min( lo, 0.0 ) );
    jointOf( high[i], joint ) = DEG2RAD( std::max( hi, 0.0 ) );
  }

  if ( !moveAll( low )  || !pause( params.pause_ms ) ) return false;
  report( joint, "low" );

  if ( !moveAll( high ) || !pause( params.pause_ms ) ) return false;
  report( joint, "high" );

  if ( !moveAll( zero ) || !pause( params.pause_ms ) ) return false;
  report( joint, "zero" );

  return true;
}

bool JointSweepTest::run()
{
  logg( "JointSweep: every joint through its range - margin %0.0f deg, abduction within +-%0.0f deg, %0.0f deg/s, %d round(s). LEGS IN THE AIR!",
        params.margin_deg, params.abduction_max_deg, params.speed_deg_s, params.rounds );

  if ( robot.isStopped() || activeLegsCount( legs ) == 0 )
  {
    logErr( "JointSweep: the robot is not running - nothing is moved" );
    return false;
  }

  ui.takeStopRequest(); // a press from before the test does not count

  const phys::JointAngles zero_q = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 );

  // Where the robot is now and where it must be again when the control loop takes over: its stand pose.
  phys::JointAngles zero[LEGS_COUNT], stand[LEGS_COUNT];

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    zero[i] = stand[i] = zero_q;

    if ( legs[i]->isActive() && !legs[i]->motors().lastCommandedJointAnglesRad( stand[i] ) )
      return abort( "sweep: no stand pose" );
  }

  if ( !moveAll( zero ) || !pause( params.pause_ms ) )
    return false;

  for ( int joint = 0; joint < 3; ++joint )
    report( joint, "zero" );

  for ( int round = 0; round < params.rounds; ++round )
    for ( int joint = 0; joint < 3; ++joint )
      if ( !sweepJoint( joint ) )
        return false;

  if ( !moveAll( stand ) || !pause( params.pause_ms ) )
    return false;

  logg( "JointSweep: done, back at the stand pose" );
  return true;
}
