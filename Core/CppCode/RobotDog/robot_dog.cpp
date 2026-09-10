#include "robot_dog.h"
#include <cmath>


RobotDog::RobotDog( RobotDogSetup const& setup, RobotDogConfig const& config, RobotMovingMode moving_mode )
  : config ( config )

  , gait   ( DogGaitType::WALK1 )

  , moving_mode ( moving_mode )

  , leg_fl ( setup.leg_fl, this->config, this->config.leg_origin_fl_mm, this->config.front_knee )
  , leg_fr ( setup.leg_fr, this->config, this->config.leg_origin_fr_mm, this->config.front_knee )
  , leg_rl ( setup.leg_rl, this->config, this->config.leg_origin_rl_mm, this->config.rear_knee  )
  , leg_rr ( setup.leg_rr, this->config, this->config.leg_origin_rr_mm, this->config.rear_knee  )

  , simple_jump_controller ( leg_fl, leg_fr, leg_rl, leg_rr )

  , is_faulted ( false )
  , dt_sum_s ( 0.0 )
{
}

RobotDog::~RobotDog()
{
}

bool RobotDog::init()
{
  DOG_LOG( "RobotDog::init()" );

  bool ok = true;
  if ( !leg_fl.init() ) ok = false;
  if ( !leg_fr.init() ) ok = false;
  if ( !leg_rl.init() ) ok = false;
  if ( !leg_rr.init() ) ok = false;

  if ( !ok )
  {
    DOG_LOG_ERR( "RobotDog::init(): at least one leg FAILED to arm -- disarming everything" );
    disarmAllLegs();
    is_faulted = true;
    return false;
  }

#if 0
  RobotDog_Leg::HipZeroCalibParams hp;
  //hp.q1_at_mid_deg     = 15.0f;   // <- insert after the measuring pass
  //hp.expected_span_deg = 150.0f;  // <- and this too

  if ( !leg_fl.calibrateHipZero( hp ) )
  {
    DOG_LOG_ERR( "RobotDog::init(): hip zero calibration FAILED -- not moving anywhere" );
    disarmAllLegs();
    is_faulted = true;
    return false;
  }

  // One-time, on a stand, to remove expected_span_deg and the new addon:
  RobotDog_Leg::ShinZeroCalibParams p;
  p.expected_span_deg  = 0.0f;   // first, measuring run
  p.max_zero_shift_deg = 0.0f;

  if ( !leg_fl.calibrateShinZero( p ) )
  {
    DOG_LOG_ERR( "RobotDog::init(): shin zero calibration FAILED -- not moving anywhere" );
    disarmAllLegs();
    is_faulted = true;
    return false;
  }
#endif

#if 0
  // Free moving leg
  RobotDog_Leg::FreeJogParams jog;
  leg_fl.jogFree( jog );
  return true;
#endif

  // Standard start: slowly to the zero position, already in the tested coordinate system.
  // homeAbduction() still needs a reliable output reference before q0 can be considered absolute across power cycles.

  RobotDog_Leg* legs[] = { &leg_fl, &leg_fr, &leg_rl, &leg_rr };
  const phys::JointAngles zero_q = phys::JointAngles::fromDeg( 0.0f, 0.0f, 0.0f );

  for ( RobotDog_Leg* leg : legs )
  {
    if ( !leg->isActive() )
      continue;

    if ( !leg->motors().moveToJointAnglesSlowly( zero_q, 100.0f ) )
    {
      DOG_LOG_ERR( "RobotDog::init(): failed to reach the startup pose" );
      disarmAllLegs();
      is_faulted = true;
      return false;
    }

    if ( !leg->setMaxLimits( 10.0f ) )
    {
      DOG_LOG_ERR( "RobotDog::init(): failed to restore run limits" );
      disarmAllLegs();
      is_faulted = true;
      return false;
    }
  }

  //
  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING )
  {
    if ( !initSimpleJump() )
    {
      disarmAllLegs();
      is_faulted = true;
      return false;
    }
  }

  return true;
}

void RobotDog::disarmAllLegs()
{
  leg_fl.motors().disarm();
  leg_fr.motors().disarm();
  leg_rl.motors().disarm();
  leg_rr.motors().disarm();
}

double RobotDog::dtSum() const // in seconds
{
  return dt_sum_s;
}

double RobotDog::myGlobalTime() // in seconds
{
  return dogTimeSeconds();
}

void RobotDog::setGaitType( DogGaitType type )
{
  double time = myGlobalTime();
  gait.setGaitTypeSmooth( type, time );
}

void RobotDog::setGaitParams( GaitParams const& params )
{
  double time = myGlobalTime();
  gait.setParamsSmooth( params, time );
}

void RobotDog::updateController( Real dt )
{
  if ( is_faulted )
    return;

  if ( !std::isfinite( dt ) || dt <= 0.0f )
  {
    DOG_LOG_ERR( "RobotDog::updateController(): invalid dt %0.7f", dt );
    disarmAllLegs();
    is_faulted = true;
    return;
  }

  dt_sum_s += static_cast<double>(dt);
  double time = myGlobalTime();

  GaitCommand cmd; // TODO
  cmd.vx = 0.0;
  cmd.vy = 0.0;
  cmd.yaw_rate = 0.0;

  switch ( moving_mode )
  {
  case RobotMovingMode::GOAL_POINTS:
    leg_fl.processGoalPoints(); // only one leg moving
    break;
  case RobotMovingMode::SIMPLE_JUMPING:
    if ( !simple_jump_controller.updateSimpleJump( time ) )
    {
      DOG_LOG_ERR( "RobotDog: jump controller failed -- disarming" );
      disarmAllLegs();
      is_faulted = true;
      return;
    }
    break;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    {
    Vector3 p_fl = gait.getFootTarget( DogLegId::FrontLeft,  time, cmd );
    Vector3 p_fr = gait.getFootTarget( DogLegId::FrontRight, time, cmd );
    Vector3 p_rl = gait.getFootTarget( DogLegId::RearLeft,   time, cmd );
    Vector3 p_rr = gait.getFootTarget( DogLegId::RearRight,  time, cmd );

    bool commands_ok = true;
    if ( !leg_fl.moveFootTo( p_fl ) ) commands_ok = false;
    if ( !leg_fr.moveFootTo( p_fr ) ) commands_ok = false;
    if ( !leg_rl.moveFootTo( p_rl ) ) commands_ok = false;
    if ( !leg_rr.moveFootTo( p_rr ) ) commands_ok = false;

    if ( !commands_ok )
    {
      DOG_LOG_ERR( "RobotDog: gait command failed -- disarming" );
      disarmAllLegs();
      is_faulted = true;
      return;
    }
    }
    break;
  }

  // Steps the simulated motors; a NO-OP on stm32 - the real motors run by themselves.
  leg_fl.update( dt );
  leg_fr.update( dt );
  leg_rl.update( dt );
  leg_rr.update( dt );
}

bool RobotDog::initSimpleJump()
{
  DOG_LOG( "RobotDog::initSimpleJump()" );

  SimpleJumpParams jump;
  jump.stand_pos = Vector3( 0.0f, 0.0f, -0.3f );

  // Stronger motion: 110 mm from crouch to full extension.
  jump.crouch_dz_m  =  0.075f;
  jump.push_dz_m    = -0.040f;
  jump.tuck_dz_m    =  0.065f;
  jump.land_dz_m    = -0.020f;

  jump.crouch_duration_ms   = 500;//450;
  jump.push_duration_ms     = 405;
  jump.tuck_duration_ms     = 220;//220;
  jump.land_duration_ms     = 280;//280;
  jump.recover_duration_ms  = 700;// 450;

  jump.prepare_timeout_ms = 4000;
  jump.arrival_timeout_ms = 1600;
  jump.repeat_pause_ms    = 300;
  jump.target_tolerance_m = 0.006f;

  double time = myGlobalTime();

  if ( !simple_jump_controller.startSimpleJump( jump, time ) )
  {
    DOG_LOG_ERR( "startSimpleJump() FAILED" );
    return false;
  }

  return true;
}
