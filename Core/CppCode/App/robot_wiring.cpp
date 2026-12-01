#include "robot_wiring.h"


// Torque constants at the joint OUTPUT, N*m per ampere of Iq (see LegActuatorsGim::Setup):
static const Real KT_ABDUCTION      = 0.83f; // LA8308 KV90 + printed 9:1
static const Real KT_GIM_STANDARD   = 0.61f; // GIM6010-8, low-resistance winding
static const Real KT_GIM_HIGHTORQUE = 1.25f; // GIM6010-8, high-resistance winding

// Stiffness between the hip / knee motors and their links, N*m/rad, per leg (see LegActuatorsGim::Setup): 0 = no compensation.
// Under load the links lag behind their motors, unseen by the encoders, and the body stands lower than the kinematics says.
//
// Measured 2026-11-17 with a ruler, floor to the bottom of the body next to each leg:
//   Straight Legs 292.5 mm at all four; the stand pose is 20 mm lower by kinematics: 272.5 mm.
//   Hold, without compensation: 267.5 mm next to FL, 265 mm next to the other three - 5 and 7.5 mm of hidden sag.
//
// What a leg hides in the stand pose (-338 mm, 54 N per leg) for a given stiffness:
//   sag, mm          4     5     6     7    7.5    8     9    10
//   N*m/rad         88    73    62    55    52    50    45    42
//
// The ruler alone says 73 for FL and 52 for the others. The marching log of the same night (where each foot met the floor again)
// fits about 42 for all four. The numbers below sit in between: a little too soft a number lifts the body a millimetre or two
// too high; too stiff a number leaves part of the sag - and the sag is what tips the body onto the lifted foot.
//
// To retune: Hold on the floor, ruler next to each leg, 272.5 mm is the goal. A corner that is LOW by x mm: go x mm to the right
// in the table from its present number (softer). A corner that is HIGH: to the left.
static const Real STIFFNESS_FL = 47.0f;//60.0f
static const Real STIFFNESS_FR = 47.0f;// TODO: check 40.0f;
static const Real STIFFNESS_RL = 47.0f;// TODO: check 43.0f;
static const Real STIFFNESS_RR = 47.0f;

// Leg length trims, mm, + = longer (RobotDogSetup::leg_length_trim_mm): what the leg calibration on the floor finds
// (the menu item "Leg Calibration"; it prints these numbers at the end). Redo it after the zeros of any hip or knee change.
static const Real LENGTH_TRIM_FL = 0.0f;
static const Real LENGTH_TRIM_FR = 0.0f;
static const Real LENGTH_TRIM_RL = 0.0f;
static const Real LENGTH_TRIM_RR = 0.0f;


RobotDogSetup makeRobotWiring( MyCan& can_front, MyCan& can_rear )
{
  RobotDogSetup s;

  // front-left
  s.leg_fl.can            = &can_front;
  s.leg_fl.motor0_node_id = 0;
  s.leg_fl.motor1_node_id = 2;
  s.leg_fl.motor2_node_id = 3;
  s.leg_fl.motor0_angle_addon_deg =  18.5f;//13.0f;//18.5f;//13.0f;
  s.leg_fl.motor1_angle_addon_deg =  36.0f; // ok
  s.leg_fl.motor2_angle_addon_deg =   8.0f; // ok
  s.leg_fl.motor0_inverted = false;
  s.leg_fl.motor1_inverted = true;
  s.leg_fl.motor2_inverted = false;
  s.leg_fl.motor0_kt_nm_per_a = KT_ABDUCTION;
  s.leg_fl.motor1_kt_nm_per_a = KT_GIM_STANDARD;
  s.leg_fl.motor2_kt_nm_per_a = KT_GIM_STANDARD;
  s.leg_fl.hip_knee_stiffness_nm_per_rad = STIFFNESS_FL;

  // front-right
  s.leg_fr.can            = &can_front;
  s.leg_fr.motor0_node_id = 1;
  s.leg_fr.motor1_node_id = 4;
  s.leg_fr.motor2_node_id = 5;
  s.leg_fr.motor0_angle_addon_deg = -11.5f;
  s.leg_fr.motor1_angle_addon_deg = -11.0f; // ok
  s.leg_fr.motor2_angle_addon_deg =  -2.5f; // ok
  s.leg_fr.motor0_inverted = false;
  s.leg_fr.motor1_inverted = true;
  s.leg_fr.motor2_inverted = false;
  s.leg_fr.motor0_kt_nm_per_a = KT_ABDUCTION;
  s.leg_fr.motor1_kt_nm_per_a = KT_GIM_STANDARD;
  s.leg_fr.motor2_kt_nm_per_a = KT_GIM_STANDARD;
  s.leg_fr.hip_knee_stiffness_nm_per_rad = STIFFNESS_FR;

  // rear-left
  s.leg_rl.can            = &can_rear;
  s.leg_rl.motor0_node_id = 1;
  s.leg_rl.motor1_node_id = 2;
  s.leg_rl.motor2_node_id = 3;
  s.leg_rl.motor0_angle_addon_deg =  17.5f;
  s.leg_rl.motor1_angle_addon_deg = -20.0f; // ok
  s.leg_rl.motor2_angle_addon_deg = -99.0f; // ok
  s.leg_rl.motor0_inverted = true;
  s.leg_rl.motor1_inverted = false;
  s.leg_rl.motor2_inverted = true;
  s.leg_rl.motor0_kt_nm_per_a = KT_ABDUCTION;
  s.leg_rl.motor1_kt_nm_per_a = KT_GIM_HIGHTORQUE;
  s.leg_rl.motor2_kt_nm_per_a = KT_GIM_STANDARD;
  s.leg_rl.hip_knee_stiffness_nm_per_rad = STIFFNESS_RL;

  // rear-right
  s.leg_rr.can            = &can_rear;
  s.leg_rr.motor0_node_id = 0;
  s.leg_rr.motor1_node_id = 4;
  s.leg_rr.motor2_node_id = 5;
  s.leg_rr.motor0_angle_addon_deg =  14.5f;//14.5f;
  s.leg_rr.motor1_angle_addon_deg =  13.5f; // ok
  s.leg_rr.motor2_angle_addon_deg = -123.0f;//-168.0f; // ok
  s.leg_rr.motor0_inverted = true;
  s.leg_rr.motor1_inverted = false;
  s.leg_rr.motor2_inverted = true;
  s.leg_rr.motor0_kt_nm_per_a = KT_ABDUCTION;
  s.leg_rr.motor1_kt_nm_per_a = KT_GIM_HIGHTORQUE;
  s.leg_rr.motor2_kt_nm_per_a = KT_GIM_STANDARD;
  s.leg_rr.hip_knee_stiffness_nm_per_rad = STIFFNESS_RR;

  s.leg_length_trim_mm[0] = LENGTH_TRIM_FL;
  s.leg_length_trim_mm[1] = LENGTH_TRIM_FR;
  s.leg_length_trim_mm[2] = LENGTH_TRIM_RL;
  s.leg_length_trim_mm[3] = LENGTH_TRIM_RR;

  return s;
}
