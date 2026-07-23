#include "robot_dog_leg.h"


LegKinematicsConfig RobotDog_Leg::makeKinematicsConfig( RobotDogConfig const& config, KneeBend knee_bend )
{
  LegKinematicsConfig c = config.leg_kinematics;
  c.preferred_knee = knee_bend;
  return c;
}

RobotDog_Leg::RobotDog_Leg( LegActuators::Setup const& actuators_setup, RobotDogConfig const& config, Vector3 const& leg_origin_body_mm, bool inverted_x, KneeBend knee_bend )
  : leg_origin_body_mm  ( leg_origin_body_mm )
  , inverted_x          ( inverted_x )

  , actuators ( actuators_setup, config )

  , lim0 ( config.abduction.min_angle_deg, config.abduction.max_angle_deg )
  , lim1 ( config.hip      .min_angle_deg, config.hip      .max_angle_deg )
  , lim2 ( config.knee     .min_angle_deg, config.knee     .max_angle_deg )

  , leg_kinematics( makeKinematicsConfig( config, knee_bend ), lim0, lim1, lim2 )

  , prev_goal_point_idx ( -1 )
  , was_moved_to_first_goal_point ( false )
{
}

void RobotDog_Leg::init()
{
  DOG_LOG( "RobotDog_Leg::init()" );

  actuators.init();

  initGoalPoints();
}


bool RobotDog_Leg::readFootPosition( Vector3& out_local_pos_m )
{
  phys::JointAngles q;
  if ( !actuators.readJointAnglesRad( q ) )
    return false;

  out_local_pos_m = leg_kinematics.forward( q );
  return true;
}

bool RobotDog_Leg::waitForAllMotorsTargetAngle()
{
  return actuators.waitForTargetAngles();
}

void RobotDog_Leg::update( Real dt )
{
  actuators.update( dt );
}
