#include "robot_dog_leg.h"
#include "MotorState/motor_state.h"
#include <Dbg/dbg.h>
#include <zygo/math/common/scalar.h>


bool RobotDog_Leg::moveFootTo( Vector3 const& target_local_pos_m ) // returns false, if can NOT move
{
  takeAllMotorsSnapshot();

  MotorState const & m0 = motors_snapshot[motor0.motorId()];
  MotorState const & m1 = motors_snapshot[motor1.motorId()];
  MotorState const & m2 = motors_snapshot[motor2.motorId()];

  const u32 now = HAL_GetTick();
  const u32 MAX_ENCODER_AGE_MS = 100;

  auto encoderIsFresh =
    [now, MAX_ENCODER_AGE_MS]( MotorState const& m )
    {
      return m.encoder.last_t != 0
          && now - m.encoder.last_t <= MAX_ENCODER_AGE_MS;
    };

  if ( !encoderIsFresh(m0) ||
       !encoderIsFresh(m1) ||
       !encoderIsFresh(m2) )
  {
    logErr(
      "moveFootTo: stale encoder data: ages %lu %lu %lu ms",
      now - m0.encoder.last_t,
      now - m1.encoder.last_t,
      now - m2.encoder.last_t
    );

    return false;
  }

  const Real a0 = motor0.motorTurnsToJointRad( m0.encoder.pos );
  const Real a1 = motor1.motorTurnsToJointRad( m1.encoder.pos );
  const Real a2 = motor2.motorTurnsToJointRad( m2.encoder.pos );
  phys::JointAngles preferred_q = actuatorAnglesToJointAnglesRad( a0, a1, a2 );

  phys::JointAngles q;
  if ( !leg_kinematics.inverse( target_local_pos_m, preferred_q, q ) )
  {
    logErr( "inverse kinematics failed.  prev_goal_point_idx %d  target_pos (%5.1f, %5.1f, %5.1f)"
        , prev_goal_point_idx
        , target_local_pos_m.x * 1000.0f, target_local_pos_m.y * 1000.0f, target_local_pos_m.z * 1000.0f );
    return false;
  }
/*
  logg( "inverse:  prev_idx %2d  target_pos (%5.1f, %5.1f, %5.1f)  q (%5.1f, %5.1f, %5.1f)"
      , prev_goal_point_idx
      , target_local_pos_m.x * 1000.0f, target_local_pos_m.y * 1000.0f, target_local_pos_m.z * 1000.0f
      , RAD2DEG(q.q0), RAD2DEG(q.q1), RAD2DEG(q.q2)
      );
*/
  setAllMotorsAnglesRad( q );
  return true;
}

bool RobotDog_Leg::waitForAllMotorsTargetAngle()
{
  bool res = true;
  if ( !motor0.waitForTargetAngle() ) res = false;
  if ( !motor1.waitForTargetAngle() ) res = false;
  if ( !motor2.waitForTargetAngle() ) res = false;
  return res;
}


void RobotDog_Leg::moveToNextGoalPoint( int next_goal_point_idx )
{
  int goal_points_count = (int)goal_points.size();
  if ( goal_points_count == 0 )
    return;

  for ( int attempt = 0; attempt < goal_points_count; ++attempt )
  {
    prev_goal_point_idx = next_goal_point_idx;
    next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

    //GoalPoint const& gp1 = goal_points[prev_goal_point_idx];
    GoalPoint const& gp2 = goal_points[next_goal_point_idx];

    //Vector3 const& p1 = gp1.p;
    Vector3 const& p2 = gp2.pos_local_m;

    //Real progress = elapsed / gp2.duration;
    //Vector3 target = Vector3::lerpVector( p1, p2, progress );

    if ( moveFootTo( p2 ) )
    {
      //logg( "next_goal_point_idx %d", next_goal_point_idx );
      return;
    }
  }

  logErr( "RobotDog_Leg::moveToNextGoalPoint( next_goal_point_idx %d )  No reachable goal points", next_goal_point_idx );
}

void RobotDog_Leg::initGoalPoints()
{
  Real switch_to_dist = 5.0f;

  goal_points.push_back( GoalPoint(   0, 0, -370, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint( 230, 0,   70, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 250, 0,   60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 250, 0,  -60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 150, 0, -120, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint( 120, 0, -300, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 180, 0, -290, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(   0, 0, -350, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -360, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -370, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(   0, -50, -280, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0,  50, -350, 10, switch_to_dist ) );

  Vector3 const& p2 = goal_points[0].pos_local_m;
  moveFootTo( p2 );
}

void RobotDog_Leg::processGoalPoints()
{
  int goal_points_count = (int)goal_points.size();
  //logg( "processGoalPoints()  goal_points_count %d", goal_points_count );
  if ( goal_points_count == 0 )
    return;

  int next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

  GoalPoint const& next_gp = goal_points[next_goal_point_idx];
  Vector3  const& p1 = next_gp.pos_local_m;

  takeAllMotorsSnapshot();
  const Real a0 = motor0.curPosRad( false );
  const Real a1 = motor1.curPosRad( false );
  const Real a2 = motor2.curPosRad( false );
  phys::JointAngles ja = actuatorAnglesToJointAnglesRad( a0, a1, a2 );

  Vector3 current_local_m = leg_kinematics.forward( ja );

  Real dist_to_goal = current_local_m.distTo( p1 );

/*
  logg( "processGoalPoints  idx %d  q0 %4.1f  q1 %4.1f  q2 %4.1f  p1 (%5.1f, %5.1f, %5.1f)  pp (%5.1f, %5.1f, %5.1f)  dist_to_goal %5.1f"
      , next_goal_point_idx
      , RAD2DEG(ja.q0), RAD2DEG(ja.q1), RAD2DEG(ja.q2)
      , p1.x * 1000.0f, p1.y * 1000.0f, p1.z * 1000.0f
      , current_local_m.x * 1000.0f, current_local_m.y * 1000.0f, current_local_m.z * 1000.0f
      , dist_to_goal * 1000.0f );
*/

  if ( !was_moved_to_first_goal_point || dist_to_goal <= next_gp.switch_dist_m )
  {
    was_moved_to_first_goal_point = true;
    HAL_Delay( 800 );
    moveToNextGoalPoint( next_goal_point_idx );
  }
}

