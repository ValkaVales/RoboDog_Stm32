#include "robot_dog_leg.h"
#include <Dbg/dbg.h>
#include "motors_consts.h"

static const Vector3f HIP_OFFSET_MM   = Vector3f( 0, 0, -60 );
static const float    THIGN_LEN_MM    = 159.0f;
static const float    SHIN_LEN_MM     = 151.0f;


RobotDog_Leg::RobotDog_Leg(
    MyCan& can_motors
  , int motor1_node_id
  , int motor2_node_id
  , int motor3_node_id
  , float motor1_angle_addon_deg
  , float motor2_angle_addon_deg
  , float motor3_angle_addon_deg
  , Vector3f const& leg_origin_world_mm
    )
  : leg_origin_world_mm ( leg_origin_world_mm )

  , motor0( can_motors, motor1_node_id, MOTOR0_MAX_VELOCITY_DEG_S, MOTOR0_MAX_OUTPUT_TORQUE_NM, 9.0f, motor1_angle_addon_deg )        // abduction
  , motor1( can_motors, motor2_node_id, MOTOR1_MAX_VELOCITY_DEG_S, MOTOR1_MAX_OUTPUT_TORQUE_NM, 8.0f, motor2_angle_addon_deg, true )  // hip
  , motor2( can_motors, motor3_node_id, MOTOR2_MAX_VELOCITY_DEG_S, MOTOR2_MAX_OUTPUT_TORQUE_NM, 8.0f, motor3_angle_addon_deg )        // knee

  , lim0 ( MIN_POS0, MAX_POS0 )
  , lim1 ( MIN_POS1, MAX_POS1 )
  , lim2 ( MIN_POS2, MAX_POS2 )

  , leg_kinematics ( HIP_OFFSET_MM, THIGN_LEN_MM, SHIN_LEN_MM, lim0, lim1, lim2 )
  , simple_jump_controller ( this )

  , prev_goal_point_idx ( -1 )
  , was_moved_to_first_goal_point ( false )
{
}

void RobotDog_Leg::init()
{
  logg( "RobotDog_Leg::init()" );

  motor0.reset();
  motor0.setLimitsDeg( 320.0f, 10.0f );
  motor0.calibrateEncoderIndex();
  motor0.setModePosition();
  motor0.setStateClosedLoop();

  motor1.reset();
  motor1.setLimitsDeg( 420.0f, 10.0f );
  motor1.setModePosition();
  motor1.setStateClosedLoop();

  motor2.reset();
  motor2.setLimitsDeg( 420.0f, 5.0f );
  motor2.setModePosition();
  motor2.setStateClosedLoop();

  motor0.setAngleDeg( 0 );
  motor1.setAngleDeg( 0 );
  motor2.setAngleDeg( 0 );

  //
  initGoalPoints();
}

// --------------------------------------------------------------------
JointAngles RobotDog_Leg::actuatorAnglesToJointAnglesRad( float a0_rad, float a1_rad, float a2_rad )
{
  JointAngles q;

  q.q0 = a0_rad;
  q.q1 = a1_rad;
  q.q2 = a2_rad - a1_rad;

  return q;
}

void RobotDog_Leg::setAllMotorsAnglesRad( JointAngles const& q )
{
  MyAssert( inRange( q.q0, MIN_POS0, MAX_POS0 ) );
  MyAssert( inRange( q.q1, MIN_POS1, MAX_POS1 ) );
  MyAssert( inRange( q.q2, MIN_POS2, MAX_POS2 ) );

  const float a0 = q.q0;
  const float a1 = q.q1;
  const float a2 = q.q1 + q.q2;

  motor0.setAngleRad( a0 );
  motor1.setAngleRad( a1 );
  motor2.setAngleRad( a2 );
}

