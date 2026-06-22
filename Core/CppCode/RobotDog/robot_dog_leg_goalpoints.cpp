#include "robot_dog_leg.h"
#include "MotorState/motor_state.h"
#include <Dbg/dbg.h>
#include <MyMath/Common/base.h>


bool RobotDog_Leg::moveFootTo( Vector3f const& target_pos ) // returns false, if can NOT move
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

  JointAngles preferred_q;
  preferred_q.q0 = motor0.motorTurnsToJointRad( m0.encoder.pos );
  preferred_q.q1 = motor1.motorTurnsToJointRad( m1.encoder.pos );
  preferred_q.q2 = motor2.motorTurnsToJointRad( m2.encoder.pos );

  JointAngles q;
  if ( !leg_kinematics.inverse( target_pos, preferred_q, q ) )
  {
    logErr( "inverse kinematics failed.  target_pos (%0.2f, %0.2f, %0.2f)", RAD2DEG(target_pos.x), RAD2DEG(target_pos.y), RAD2DEG(target_pos.z) );
    return false;
  }

  motor0.setAngleRad( q.q0 );
  motor1.setAngleRad( q.q1 );
  motor2.setAngleRad( q.q2 );
  return true;
}

void RobotDog_Leg::moveToNextGoalPoint( int next_goal_point_idx )
{
  int goal_points_count = (int)goal_points.size();

  while ( true )
  {
    prev_goal_point_idx = next_goal_point_idx;
    next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

    Vector3f const& p2 = goal_points[next_goal_point_idx].p;
    if ( moveFootTo( p2 ) )
      break;
  }
}

void RobotDog_Leg::initGoalPoints()
{
  float switch_to_dist = 0.1;

  goal_points.push_back( GoalPoint( leg_origin_world_mm, -250, 0,   60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( leg_origin_world_mm, -150, 0,  110, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( leg_origin_world_mm, -250, 0,  -60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( leg_origin_world_mm, -150, 0, -120, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint( leg_origin_world_mm,   120, 0, -300, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( leg_origin_world_mm,   120, 0, -200, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( leg_origin_world_mm,   180, 0, -290, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint( leg_origin_world_mm,     0, 0, -195, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( leg_origin_world_mm,     0, 0, -350, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint( leg_origin_world_mm,    0, -150, -195, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( leg_origin_world_mm,    0,  100, -350, 10, switch_to_dist ) );

  Vector3f const& p2 = goal_points[0].p;
  moveFootTo( p2 );
}

void RobotDog_Leg::processGoalPoints()
{
  int goal_points_count = (int)goal_points.size();
  int next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

  GoalPoint const& next_gp = goal_points[next_goal_point_idx];

  //Vector3f const& p0 = (prev_goal_point_idx < 0) ? start_point : goal_points[prev_goal_point_idx].p;
  Vector3f const& p1 = next_gp.p;

  JointAngles ja;
  ja.q0 = motor0.curPosRad();
  ja.q1 = motor1.curPosRad();
  ja.q2 = motor2.curPosRad();

  Vector3f cur_p = leg_kinematics.forward( ja );

  float dist_to_goal = cur_p.distTo( p1 );

  if ( dist_to_goal <= next_gp.switch_dist )
    moveToNextGoalPoint( next_goal_point_idx );
}

