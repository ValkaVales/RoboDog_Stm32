#include "robot_dog_leg.h"
#include "MotorState/motor_state.h"
#include <Dbg/dbg.h>
#include <MyMath/Common/base.h>


bool RobotDog_Leg::moveFootTo( Vector3f const& target_local_pos_m ) // returns false, if can NOT move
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
  if ( !leg_kinematics.inverse( target_local_pos_m, preferred_q, q ) )
  {
    logErr( "inverse kinematics failed.  prev_goal_point_idx %d  target_pos (%0.2f, %0.2f, %0.2f)", prev_goal_point_idx, RAD2DEG(target_local_pos_m.x), RAD2DEG(target_local_pos_m.y), RAD2DEG(target_local_pos_m.z) );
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
  if ( !goal_points_count )
    return;

  for ( int attempt = 0; attempt < goal_points_count; ++attempt )
  {
    prev_goal_point_idx = next_goal_point_idx;
    next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

    //GoalPoint const& gp1 = goal_points[prev_goal_point_idx];
    GoalPoint const& gp2 = goal_points[next_goal_point_idx];

    //Vector3f const& p1 = gp1.p;
    Vector3f const& p2 = gp2.pos_local_m;

    //float progress = elapsed / gp2.duration;
    //Vector3f target = Vector3f::lerp( p1, p2, progress );

    if ( moveFootTo( p2 ) )
    {
      logg( "next_goal_point_idx %d", next_goal_point_idx );
      return;
    }
  }

  logErr( "RobotDog_Leg::moveToNextGoalPoint( next_goal_point_idx %d )  No reachable goal points", next_goal_point_idx );
}

void RobotDog_Leg::initGoalPoints()
{
  float switch_to_dist = 5.0f;

  goal_points.push_back( GoalPoint( 230, 0,   80, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 230, 0,   70, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 230, 0,   65, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 250, 0,   60, 10, switch_to_dist ) );
  //goal_points.push_back( GoalPoint( 150, 0,  110, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 250, 0,  -60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 150, 0, -120, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint( 120, 0, -300, 10, switch_to_dist ) );
  //goal_points.push_back( GoalPoint( 120, 0, -200, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 180, 0, -290, 10, switch_to_dist ) );

  //goal_points.push_back( GoalPoint(   0, 0, -195, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -350, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -360, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -370, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -375, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(   0, -50, -280, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0,  50, -350, 10, switch_to_dist ) );

  Vector3f const& p2 = goal_points[0].pos_local_m;
  moveFootTo( p2 );
}

void RobotDog_Leg::processGoalPoints()
{
  int goal_points_count = (int)goal_points.size();
  //logg( "processGoalPoints()  goal_points_count %d", goal_points_count );
  if ( !goal_points_count )
    return;

  int next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

  GoalPoint const& next_gp = goal_points[next_goal_point_idx];

  //Vector3f const& p0 = (prev_goal_point_idx < 0) ? start_point : goal_points[prev_goal_point_idx].p;
  Vector3f const& p1 = next_gp.pos_local_m;

  JointAngles ja;
  ja.q0 = motor0.curPosRad();
  ja.q1 = motor1.curPosRad();
  ja.q2 = motor2.curPosRad();

  Vector3f current_local_m = leg_kinematics.forward( ja );

  float dist_to_goal = current_local_m.distTo( p1 );

  //logg( "processGoalPoints()  next_goal_point_idx %d  q0 %0.2f  q1 %0.2f  q2 %0.2f  dist_to_goal %0.2f", next_goal_point_idx, ja.q0, ja.q1, ja.q2, dist_to_goal );

  if ( !was_moved_to_first_goal_point || dist_to_goal <= next_gp.switch_dist_m )
  {
    was_moved_to_first_goal_point = true;
    HAL_Delay( 3000 );
    moveToNextGoalPoint( next_goal_point_idx );
  }
}

