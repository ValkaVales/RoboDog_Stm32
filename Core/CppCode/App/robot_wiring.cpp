#include "robot_wiring.h"


// Torque constants at the joint OUTPUT, N*m per ampere of Iq (see LegActuatorsGim::Setup):
static const Real KT_ABDUCTION      = 0.83f; // LA8308 KV90 + printed 9:1
static const Real KT_GIM_STANDARD   = 0.61f; // GIM6010-8, low-resistance winding
static const Real KT_GIM_HIGHTORQUE = 1.25f; // GIM6010-8, high-resistance winding


RobotDogSetup makeRobotWiring( MyCan& can_front, MyCan& can_rear )
{
  RobotDogSetup s;

  // front-left
  s.leg_fl.can            = &can_front;
  s.leg_fl.motor0_node_id = 0;
  s.leg_fl.motor1_node_id = 2;
  s.leg_fl.motor2_node_id = 3;
  s.leg_fl.motor0_angle_addon_deg =  12.0f;
  s.leg_fl.motor1_angle_addon_deg =  35.0f;
  s.leg_fl.motor2_angle_addon_deg =  10.0f;
  s.leg_fl.motor0_inverted = false;
  s.leg_fl.motor1_inverted = true;
  s.leg_fl.motor2_inverted = false;
  s.leg_fl.motor0_kt_nm_per_a = KT_ABDUCTION;
  s.leg_fl.motor1_kt_nm_per_a = KT_GIM_STANDARD;
  s.leg_fl.motor2_kt_nm_per_a = KT_GIM_STANDARD;

  // front-right
  s.leg_fr.can            = &can_front;
  s.leg_fr.motor0_node_id = 1;
  s.leg_fr.motor1_node_id = 4;
  s.leg_fr.motor2_node_id = 5;
  s.leg_fr.motor0_angle_addon_deg = -12.0f;
  s.leg_fr.motor1_angle_addon_deg = -11.0f;
  s.leg_fr.motor2_angle_addon_deg =   1.0f;
  s.leg_fr.motor0_inverted = false;
  s.leg_fr.motor1_inverted = true;
  s.leg_fr.motor2_inverted = false;
  s.leg_fr.motor0_kt_nm_per_a = KT_ABDUCTION;
  s.leg_fr.motor1_kt_nm_per_a = KT_GIM_STANDARD;
  s.leg_fr.motor2_kt_nm_per_a = KT_GIM_STANDARD;

  // rear-left
  s.leg_rl.can            = &can_rear;
  s.leg_rl.motor0_node_id = 1;
  s.leg_rl.motor1_node_id = 2;
  s.leg_rl.motor2_node_id = 3;
  s.leg_rl.motor0_angle_addon_deg =  17.0f;
  s.leg_rl.motor1_angle_addon_deg = -22.0f;
  s.leg_rl.motor2_angle_addon_deg = -54.0f;
  s.leg_rl.motor0_inverted = true;
  s.leg_rl.motor1_inverted = false;
  s.leg_rl.motor2_inverted = true;
  s.leg_rl.motor0_kt_nm_per_a = KT_ABDUCTION;
  s.leg_rl.motor1_kt_nm_per_a = KT_GIM_HIGHTORQUE;
  s.leg_rl.motor2_kt_nm_per_a = KT_GIM_STANDARD;

  // rear-right
  s.leg_rr.can            = &can_rear;
  s.leg_rr.motor0_node_id = 0;
  s.leg_rr.motor1_node_id = 4;
  s.leg_rr.motor2_node_id = 5;
  s.leg_rr.motor0_angle_addon_deg =  14.0f;
  s.leg_rr.motor1_angle_addon_deg =  13.0f;
  s.leg_rr.motor2_angle_addon_deg = -46.0f;
  s.leg_rr.motor0_inverted = true;
  s.leg_rr.motor1_inverted = false;
  s.leg_rr.motor2_inverted = true;
  s.leg_rr.motor0_kt_nm_per_a = KT_ABDUCTION;
  s.leg_rr.motor1_kt_nm_per_a = KT_GIM_HIGHTORQUE;
  s.leg_rr.motor2_kt_nm_per_a = KT_GIM_STANDARD;

  return s;
}
