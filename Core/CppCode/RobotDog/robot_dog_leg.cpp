#include "robot_dog_leg.h"
#include <Dbg/dbg.h>


const float MOTOR0_MAX_VELOCITY_DEG_S =  50.0f;
const float MOTOR1_MAX_VELOCITY_DEG_S = 120.0f; // 120 - nominal, 420 - maximum (with max voltage, without load)
const float MOTOR2_MAX_VELOCITY_DEG_S = 150.0f;

const float MOTOR0_MAX_OUTPUT_TORQUE_NM = 10.0f;
const float MOTOR1_MAX_OUTPUT_TORQUE_NM =  5.0f;
const float MOTOR2_MAX_OUTPUT_TORQUE_NM =  5.0f;

const float MIN_POS0 =  -45.0f;
const float MAX_POS0 =   45.0f;

const float MIN_POS1 =  -70.0f;//-50;
const float MAX_POS1 =   70.0f;//100;

const float MIN_POS2 = -90.0f;//-130;// -90;
const float MAX_POS2 =  90.0f;//130;//100;


RobotDog_Leg::RobotDog_Leg(
    MyCan& can_motors
  , int motor1_node_id
  , int motor2_node_id
  , int motor3_node_id
  , Vector3f const& leg_origin_world_mm
    )
  : leg_origin_world_mm ( leg_origin_world_mm )

  , motor0( can_motors, motor1_node_id, MOTOR0_MAX_VELOCITY_DEG_S, MOTOR0_MAX_OUTPUT_TORQUE_NM, 9.0f,  15.0f )        // abduction
  , motor1( can_motors, motor2_node_id, MOTOR1_MAX_VELOCITY_DEG_S, MOTOR1_MAX_OUTPUT_TORQUE_NM, 8.0f,  83.0f )        // hip
  , motor2( can_motors, motor3_node_id, MOTOR2_MAX_VELOCITY_DEG_S, MOTOR2_MAX_OUTPUT_TORQUE_NM, 8.0f, 135.0f, true )  // knee

  , lim0 ( MIN_POS0, MAX_POS0 )
  , lim1 ( MIN_POS1, MAX_POS1 )
  , lim2 ( MIN_POS2, MAX_POS2 )

  , leg_kinematics ( Vector3f( 0, 0, -60 ), 159, 151, lim0, lim1, lim2 )

  , prev_goal_point_idx ( -1 )
  , was_moved_to_first_goal_point ( false )
{
}

void RobotDog_Leg::init()
{
  logg( "RobotDog_Leg::init()" );

  motor0.reset();
  motor0.setLimitsDeg( 120.0f, 10.0f );
  motor0.calibrateEncoderIndex();
  motor0.setModePosition();
  motor0.setStateClosedLoop();

  motor1.reset();
  motor1.setLimitsDeg( 120.0f, 10.0f );
  motor1.setModePosition();
  motor1.setStateClosedLoop();

  motor2.reset();
  motor2.setLimitsDeg( 120.0f, 10.0f );
  motor2.setModePosition();
  motor2.setStateClosedLoop();

  motor0.setAngleDeg( 0 );
  motor1.setAngleDeg( 0 );
  motor2.setAngleDeg( 0 );

  //
  start_point = leg_kinematics.forward( JointAngles( 0, 0, 0 ) );

  initGoalPoints();
}

