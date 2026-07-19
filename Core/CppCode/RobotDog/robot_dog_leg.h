#pragma once

//#include <zygo/physics/body/articulated_body.h>
//#include "motor_joint_controller.h"
#include "leg_kinematics.h"
#include <Motor/Gim6010/gim6010.h>
#include <vector>

//using namespace zygo;


class RobotDog_Leg
{
private:
  struct GoalPoint
  {
    Vector3 pos_local_m;
    Real duration_s; // TODO: use it
    Real max_duration_s; // TODO: terminate movement to this point if exceeded
    Real switch_dist_m;

    GoalPoint( Vector3 const& pos_local_m, Real duration_s, Real switch_dist_mm )
      : pos_local_m   ( pos_local_m )
      , duration_s    ( duration_s )
      , switch_dist_m ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}

    GoalPoint( Real x_local_mm, Real y_local_mm, Real z_local_mm, Real duration_s, Real switch_dist_mm )
      : pos_local_m   ( x_local_mm / MILLIMETERS_IN_METER, y_local_mm / MILLIMETERS_IN_METER, z_local_mm / MILLIMETERS_IN_METER )
      , duration_s    ( duration_s )
      , switch_dist_m ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}
  };

private:
  Vector3 leg_origin_world_mm;
  //bool inverted_x;

  Gim6010 motor0; // abduction
  Gim6010 motor1; // hip
  Gim6010 motor2; // knee

  phys::JointLimits lim0; // for motor0
  phys::JointLimits lim1;
  phys::JointLimits lim2;

  //
  LegKinematics leg_kinematics;

  std::vector<GoalPoint> goal_points;
  int prev_goal_point_idx;
  bool was_moved_to_first_goal_point;

public:
  RobotDog_Leg(
        MyCan& can_motors
      , int motor1_node_id
      , int motor2_node_id
      , int motor3_node_id
      , Real motor1_angle_addon_deg
      , Real motor2_angle_addon_deg
      , Real motor3_angle_addon_deg
      , Vector3 const& leg_origin_world_mm
      );

  void init();

  Gim6010& abduction () { return motor0; }
  Gim6010& hip       () { return motor1; }
  Gim6010& knee      () { return motor2; }

  Gim6010 const& abduction () const { return motor0; }
  Gim6010 const& hip       () const { return motor1; }
  Gim6010 const& knee      () const { return motor2; }

  Vector3 const& legOriginWorldMm() const { return leg_origin_world_mm; }

  bool moveFootTo( Vector3 const& target_local_pos_m ); // returns false, if can NOT move
  bool waitForAllMotorsTargetAngle();

  // Gently moves each joint to both mechanical stops, measures the achievable range in the CURRENT reference frame (zero remains unchanged),
  // indents by margin_deg and stores the result in lim0/lim1/lim2 and in the kinematics.
  // Returns false if at least one joint is not calibrated (in this case, the limits remain unchanged).
  // Requires a closed loop and a valid zero (after init()).
  // Start with the FREE leg.
  bool calibrateJointLimits( Real margin_deg = 3.0f );

  //
  void processGoalPoints();

private:
  void setAllMotorsAnglesRad( phys::JointAngles const& q );
  static phys::JointAngles actuatorAnglesToJointAnglesRad( Real a0_rad, Real a1_rad, Real a2_rad );

  void initGoalPoints();
  void moveToNextGoalPoint( int next_goal_point_idx );
};

