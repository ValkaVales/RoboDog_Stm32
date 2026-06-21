#include "robot_dog.h"


RobotDog::RobotDog( MyCan& can_motors_forward, MyCan& can_motors_backward )
  : gait ( DogGaitType::WALK1 )

  //, moving_mode ( RobotMovingMode::PHASE_BASED_PARAMETRIC )
  , moving_mode ( RobotMovingMode::GOAL_POINTS )

  , leg_fl ( can_motors_forward , 1, 2, 3, Vector3f(  250, -170, 400 ), true )
  //, leg_fr ( can_motors_forward , Vector3f(  250,  170, 400 ), true )
  //, leg_rl ( can_motors_backward, Vector3f( -250, -170, 400 ) )
  //, leg_rr ( can_motors_backward, Vector3f( -250,  170, 400 ) )
{
  //Vector3f const p1 = leg_fl.legOriginWorldMm();
  //Vector3f const p2 = leg_fr.legOriginWorldMm();
  //Vector3f const p3 = leg_rl.legOriginWorldMm();
  //Vector3f const p4 = leg_rr.legOriginWorldMm();
}

RobotDog::~RobotDog()
{
}

float RobotDog::myGlobalTime()
{
  return HAL_GetTick();
}

void RobotDog::setGaitType( DogGaitType type )
{
  float time = myGlobalTime();

  gait.setGaitTypeSmooth( type, time );
}

void RobotDog::updateController( float dt )
{
  float time = myGlobalTime();

  GaitCommand cmd; // TODO
  cmd.vx = 0.0;
  cmd.vy = 0.0;
  cmd.yaw_rate = 0.0;

  switch ( moving_mode )
  {
  case RobotMovingMode::GOAL_POINTS:
    leg_fl.processGoalPoints(); // only one leg moving
    break;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    Vector3f p_fl = gait.getFootTarget( DogLegId::FrontLeft,  time, cmd );
    //Vector3f p_fr = gait.getFootTarget( DogLegId::FrontRight, time, cmd );
    //Vector3f p_rl = gait.getFootTarget( DogLegId::RearLeft,   time, cmd );
    //Vector3f p_rr = gait.getFootTarget( DogLegId::RearRight,  time, cmd );

    leg_fl.moveFootTo( p_fl );
    //leg_fr.moveFootTo( p_fr );
    //leg_rl.moveFootTo( p_rl );
    //leg_rr.moveFootTo( p_rr );
    break;
  }

  //
  leg_fl.update( dt );
  //leg_fr.update( dt );
  //leg_rl.update( dt );
  //leg_rr.update( dt );
}

