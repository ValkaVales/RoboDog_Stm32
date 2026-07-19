#include "robot_dog.h"
#include <Dbg/dbg.h>


RobotDog::RobotDog( MyCan& can_motors_forward, MyCan& can_motors_backward )
  : gait ( DogGaitType::WALK1 )

  //, moving_mode ( RobotMovingMode::GOAL_POINTS )
  , moving_mode ( RobotMovingMode::PHASE_BASED_PARAMETRIC )
  //, moving_mode ( RobotMovingMode::SIMPLE_JUMPING )

  , leg_fl ( can_motors_forward , 1, 2, 3, 15.0f, 83.0f, 119.0f, Vector3(  250, -170, 400 ) )
  //, leg_fl ( can_motors_forward , 1, 2, 3, 15.0f, 165.0f, 40.0f, Vector3(  250, -170, 400 ) )
  //, leg_fr ( can_motors_forward , Vector3(  250,  170, 400 ) )
  //, leg_rl ( can_motors_backward, Vector3( -250, -170, 400 ) )
  //, leg_rr ( can_motors_backward, Vector3( -250,  170, 400 ) )

  , simple_jump_controller ( leg_fl )
{
  //Vector3 const p1 = leg_fl.legOriginWorldMm();
  //Vector3 const p2 = leg_fr.legOriginWorldMm();
  //Vector3 const p3 = leg_rl.legOriginWorldMm();
  //Vector3 const p4 = leg_rr.legOriginWorldMm();
}

RobotDog::~RobotDog()
{
}

void RobotDog::init()
{
  logg( "RobotDog::init()" );
  leg_fl.init();

  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING )
    initSimpleJump();

  //HAL_Delay( 3000 );
  //while ( true ) {}

  //leg_fl.detectJointLimits(); // calibration
  //leg_fl.calibrateJointLimits();

  //HAL_Delay( 3000 );
}

double RobotDog::myGlobalTime() // in seconds
{
  static const u32 start_tick = HAL_GetTick();

  const u32 elapsed_ms = HAL_GetTick() - start_tick;

  return static_cast<double>(elapsed_ms) * 0.001f;
}

void RobotDog::setGaitType( DogGaitType type )
{
  double time = myGlobalTime();

  gait.setGaitTypeSmooth( type, time );
}

void RobotDog::updateController()
{
  double time = myGlobalTime();
  //logg( "RobotDog::updateController()  time %0.2f", time );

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
      //Vector3 p_fr = gait.getFootTarget( DogLegId::FrontRight, time, cmd );
      //Vector3 p_rl = gait.getFootTarget( DogLegId::RearLeft,   time, cmd );
      //Vector3 p_rr = gait.getFootTarget( DogLegId::RearRight,  time, cmd );

      leg_fl.moveFootTo( p_fl );
      //leg_fr.moveFootTo( p_fr );
      //leg_rl.moveFootTo( p_rl );
      //leg_rr.moveFootTo( p_rr );
    }
    break;
  }
}

void RobotDog::initSimpleJump()
{
  logg( "RobotDog::initSimpleJump()" );

  SimpleJumpParams jump;
  jump.stand_pos = Vector3( 0.0f, 0.0f, -0.3f );

  jump.crouch_dz_m  =  0.010f;  // First, shorten the leg by 10 mm.
  jump.push_dz_m    = -0.015f;  // Then pull it out relative to the stand by 15 mm.
  jump.tuck_dz_m    =  0.010f;  // After pushing, press down by 10 mm.
  jump.land_dz_m    = -0.003f;  // To land, pull it out slightly relative to the stand.

  jump.crouch_duration_ms   = 600;
  jump.push_duration_ms     = 300;
  jump.tuck_duration_ms     = 200;
  jump.land_duration_ms     = 350;
  jump.recover_duration_ms  = 600;

  double time = myGlobalTime();

  if ( !simple_jump_controller.startSimpleJump( jump, time ) )
    logErr( "startSimpleJump() FAILED" );
}

