#include "robot_dog.h"


RobotDog::RobotDog( RobotDogSetup const& setup, RobotDogConfig const& config, RobotMovingMode moving_mode )
  : config ( config )

  , gait   ( DogGaitType::WALK1 )

  , moving_mode ( moving_mode )

  , leg_fl ( setup.leg_fl, this->config, this->config.leg_origin_fl_mm, this->config.front_knee )
  , leg_fr ( setup.leg_fr, this->config, this->config.leg_origin_fr_mm, this->config.front_knee )
  , leg_rl ( setup.leg_rl, this->config, this->config.leg_origin_rl_mm, this->config.rear_knee  )
  , leg_rr ( setup.leg_rr, this->config, this->config.leg_origin_rr_mm, this->config.rear_knee  )

  , simple_jump_controller ( leg_fl, leg_fr, leg_rl, leg_rr )
{
}

RobotDog::~RobotDog()
{
}

void RobotDog::init()
{
  DOG_LOG( "RobotDog::init()" );

  leg_fl.init();
  leg_fr.init();
  leg_rl.init();
  leg_rr.init();

  //leg_fl.calibrateShinZero();

  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING )
    initSimpleJump();

  //leg_fl.calibrateJointLimits(); // calibration; stm32 only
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
    simple_jump_controller.updateSimpleJump( time );
    break;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    {
    Vector3 p_fl = gait.getFootTarget( DogLegId::FrontLeft,  time, cmd );
    Vector3 p_fr = gait.getFootTarget( DogLegId::FrontRight, time, cmd );
    Vector3 p_rl = gait.getFootTarget( DogLegId::RearLeft,   time, cmd );
    Vector3 p_rr = gait.getFootTarget( DogLegId::RearRight,  time, cmd );

    leg_fl.moveFootTo( p_fl );
    leg_fr.moveFootTo( p_fr );
    leg_rl.moveFootTo( p_rl );
    leg_rr.moveFootTo( p_rr );
    }
    break;
  }

  // Steps the simulated motors; a NO-OP on stm32 - the real motors run by themselves.
  leg_fl.update( dt );
  leg_fr.update( dt );
  leg_rl.update( dt );
  leg_rr.update( dt );
}

void RobotDog::initSimpleJump()
{
  DOG_LOG( "RobotDog::initSimpleJump()" );

  SimpleJumpParams jump;
  jump.stand_pos = Vector3( 0.0f, 0.0f, -0.3f );

  // Stronger motion: 110 mm from crouch to full extension.
  jump.crouch_dz_m  =  0.075f;
  jump.push_dz_m    = -0.050f;
  jump.tuck_dz_m    =  0.065f;
  jump.land_dz_m    = -0.020f;

  jump.crouch_duration_ms   = 500;//450;
  jump.push_duration_ms     = 105;
  jump.tuck_duration_ms     = 100;//220;
  jump.land_duration_ms     = 200;//280;
  jump.recover_duration_ms  = 700;// 450;

  jump.prepare_timeout_ms = 4000;
  jump.arrival_timeout_ms = 1600;
  jump.repeat_pause_ms    = 300;
  jump.target_tolerance_m = 0.006f;

  double time = myGlobalTime();

  if ( !simple_jump_controller.startSimpleJump( jump, time ) )
    DOG_LOG_ERR( "startSimpleJump() FAILED" );
}
