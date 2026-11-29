#include "robot_dog_leg.h"


bool RobotDog_Leg::calcJointAnglesForFootTarget( Vector3 const& target_local_pos_m, phys::JointAngles& out_q )
{
  // Current pose seeds the preferred IK branch.
  phys::JointAngles preferred_q;
  if ( !actuators.readJointAnglesRad( preferred_q ) )
    return false; // stale encoder data; already reported by the actuators

  if ( !leg_kinematics.inverse( target_local_pos_m, preferred_q, out_q ) )
  {
    DOG_LOG_ERR( "%s: inverse kinematics failed - target (%5.1f, %5.1f, %5.1f) mm, prev_goal_point_idx %d"
        , leg_name
        , target_local_pos_m.x * 1000.0f, target_local_pos_m.y * 1000.0f, target_local_pos_m.z * 1000.0f
        , prev_goal_point_idx );
    return false;
  }

  return true;
}

bool RobotDog_Leg::calcJointAnglesForReachableFootTarget( Vector3 const& target_local_pos_m, phys::JointAngles& out_q )
{
  phys::JointAngles current_q;
  if ( !actuators.readJointAnglesRad( current_q ) )
    return false; // stale encoder data; already reported by the actuators

  if ( leg_kinematics.inverse( target_local_pos_m, current_q, out_q ) )
    return true;

  // The current foot position is reachable by definition. If even it does not solve, something is really wrong - fail as before.
  const Vector3 from = leg_kinematics.forward( current_q );

  if ( !leg_kinematics.inverse( from, current_q, out_q ) )
  {
    DOG_LOG_ERR( "%s: IK fails even at the current foot (%5.1f, %5.1f, %5.1f)", leg_name, from.x * 1000.0f, from.y * 1000.0f, from.z * 1000.0f );
    return false;
  }

  // Bisection on the segment current -> target: out_q always holds the furthest point that solved. 8 steps = 1/256 of the segment.
  Real lo = REAL_ZERO;
  Real hi = REAL_ONE;
  phys::JointAngles q_try;

  for ( int it = 0; it < 8; ++it )
  {
    const Real mid = REAL_HALF * ( lo + hi );

    if ( leg_kinematics.inverse( from + ( target_local_pos_m - from ) * mid, current_q, q_try ) )
    {
      lo = mid;
      out_q = q_try;
    } else
    {
      hi = mid;
    }
  }

  ++ik_clamp_count; // no log line: during training this happens on every slope edge, in every thread
  return true;
}

bool RobotDog_Leg::moveFootToReachable( Vector3 const& target_local_pos_m )
{
  phys::JointAngles q;
  if ( !calcJointAnglesForReachableFootTarget( target_local_pos_m, q ) )
    return false;

  return setJointAnglesRad( q );
}

bool RobotDog_Leg::moveFootTo( Vector3 const& target_local_pos_m ) // returns false, if can NOT move
{
  phys::JointAngles q;
  if ( !calcJointAnglesForFootTarget( target_local_pos_m, q ) )
    return false;

  return setJointAnglesRad( q );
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
      //DOG_LOG( "next_goal_point_idx %d", next_goal_point_idx );
      return;
    }
  }

  DOG_LOG_ERR( "%s: no reachable goal points (moveToNextGoalPoint, next_goal_point_idx %d)", leg_name, next_goal_point_idx );
}

void RobotDog_Leg::initGoalPoints()
{
  Real switch_to_dist = 5.0f;

  goal_points.push_back( GoalPoint(   0, 0, -362, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint( -230, 0,   70, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( -250, 0,   60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( -250, 0,  -60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( -150, 0, -120, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint( -120, 0, -300, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( -180, 0, -290, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(   0, 0, -350, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -360, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -370, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(   0, -50, -280, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0,  50, -350, 10, switch_to_dist ) );
}

void RobotDog_Leg::processGoalPoints()
{
  int goal_points_count = (int)goal_points.size();
  if ( goal_points_count == 0 )
    return;

  // Start the test trajectory here
  if ( !was_moved_to_first_goal_point )
  {
    if ( moveFootTo( goal_points[0].pos_local_m ) )
      was_moved_to_first_goal_point = true;
    return;
  }

  int next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

  GoalPoint const& next_gp = goal_points[next_goal_point_idx];

  //Vector3 const& p0 = (prev_goal_point_idx < 0) ? start_point : goal_points[prev_goal_point_idx].pos_local_m;
  Vector3 const& p1 = next_gp.pos_local_m;

  phys::JointAngles ja;
  if ( !actuators.readJointAnglesRad( ja ) )
    return; // stale encoder data; try again on the next tick

  Vector3 current_local_m = leg_kinematics.forward( ja );

  Real dist_to_goal = current_local_m.distTo( p1 );

  if ( dist_to_goal <= next_gp.switch_dist_m )
  {
    dogDelayMs( 800 ); // pause between the points; a NO-OP on PC - the sim must keep stepping
    moveToNextGoalPoint( next_goal_point_idx );
  }
}
