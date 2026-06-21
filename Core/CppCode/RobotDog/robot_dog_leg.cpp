#include "robot_dog_leg.h"


const float MOTOR0_MAX_VELOCITY =  50;
const float MOTOR1_MAX_VELOCITY = 120;
const float MOTOR2_MAX_VELOCITY = 150;

const float MOTOR0_MAX_TORQUE = 20;
const float MOTOR1_MAX_TORQUE = 10;
const float MOTOR2_MAX_TORQUE = 10;

const float MIN_POS0 =  -45;
const float MAX_POS0 =   45;

const float MIN_POS1 =  -70;//-50;
const float MAX_POS1 =   70;//100;

const float MIN_POS2 = -90;//-130;// -90;
const float MAX_POS2 =  90;//130;//100;


RobotDog_Leg::RobotDog_Leg(
    MyCan& can_motors
  , int motor1_node_id
  , int motor2_node_id
  , int motor3_node_id
  , Vector3f const& leg_origin_world_mm
  , bool inverted_x
    )
  : leg_origin_world_mm ( leg_origin_world_mm )
  , inverted_x          ( inverted_x )

  , motor0( can_motors, motor1_node_id, MOTOR0_MAX_VELOCITY, MOTOR0_MAX_TORQUE, 9.0f,  15.0f )        // abduction
  , motor1( can_motors, motor2_node_id, MOTOR1_MAX_VELOCITY, MOTOR1_MAX_TORQUE, 8.0f,  83.0f )        // hip
  , motor2( can_motors, motor3_node_id, MOTOR2_MAX_VELOCITY, MOTOR2_MAX_TORQUE, 8.0f, 135.0f, true )  // knee

  , lim0 ( MIN_POS0, MAX_POS0 )
  , lim1 ( MIN_POS1, MAX_POS1 )
  , lim2 ( MIN_POS2, MAX_POS2 )

  , leg_kinematics ( Vector3f( 0, 0, -60 ), 159, 151, lim0, lim1, lim2 )

  , prev_goal_point_idx ( -1 )
{
  start_point = leg_kinematics.forward( JointAngles( 0, 0, 0 ) );

  initGoalPoints();
}

void RobotDog_Leg::update( float dt )
{
  //motor0.update( dt );
  //motor1.update( dt );
  //motor2.update( dt );
}



