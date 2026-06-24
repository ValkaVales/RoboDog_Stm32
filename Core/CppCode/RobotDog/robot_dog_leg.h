#pragma once

#include "leg_kinematics.h"
#include "simple_jump.h"
#include <Motor/Gim6010/gim6010.h>
#include <vector>


class RobotDog_Leg
{
private:
  struct GoalPoint
  {
    Vector3f pos_local_m;
    float duration_s; // TODO: use it
    float max_duration_s; // TODO: terminate movement to this point if exceeded
    float switch_dist_m;

    GoalPoint( Vector3f const& pos_local_m, float duration_s, float switch_dist_mm )
      : pos_local_m   ( pos_local_m )
      , duration_s    ( duration_s )
      , switch_dist_m ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}

    GoalPoint( float x_local_mm, float y_local_mm, float z_local_mm, float duration_s, float switch_dist_mm )
      : pos_local_m   ( x_local_mm / MILLIMETERS_IN_METER, y_local_mm / MILLIMETERS_IN_METER, z_local_mm / MILLIMETERS_IN_METER )
      , duration_s    ( duration_s )
      , switch_dist_m ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}
  };

private:
  Vector3f leg_origin_world_mm;

  Gim6010 motor0; // abduction
  Gim6010 motor1; // hip
  Gim6010 motor2; // knee

  JointLimits lim0; // for motor0
  JointLimits lim1;
  JointLimits lim2;

  //
  LegKinematics leg_kinematics;
  SimpleJumpController simple_jump_controller;

  std::vector<GoalPoint> goal_points;
  int prev_goal_point_idx;
  bool was_moved_to_first_goal_point;

public:
  RobotDog_Leg(
        MyCan& can_motors
      , int motor1_node_id
      , int motor2_node_id
      , int motor3_node_id
      , float motor1_angle_addon_deg
      , float motor2_angle_addon_deg
      , float motor3_angle_addon_deg
      , Vector3f const& leg_origin_world_mm
      );

  void init();

  Gim6010& abduction () { return motor0; }
  Gim6010& hip       () { return motor1; }
  Gim6010& knee      () { return motor2; }

  Gim6010 const& abduction () const { return motor0; }
  Gim6010 const& hip       () const { return motor1; }
  Gim6010 const& knee      () const { return motor2; }

  Vector3f const& legOriginWorldMm() const { return leg_origin_world_mm; }

  bool moveFootTo( Vector3f const& target_local_pos_m ); // returns false, if can NOT move

  // Gently moves each joint to both mechanical stops, measures the achievable range in the CURRENT reference frame (zero remains unchanged),
  // indents by margin_deg and stores the result in lim0/lim1/lim2 and in the kinematics.
  // Returns false if at least one joint is not calibrated (in this case, the limits remain unchanged).
  // Requires a closed loop and a valid zero (after init()).
  // Start with the FREE leg.
  bool calibrateJointLimits( float margin_deg = 3.0f );

  //
  void processGoalPoints();

private:
  void setAllMotorsAnglesRad( JointAngles const& q );
  static JointAngles actuatorAnglesToJointAnglesRad( float a0_rad, float a1_rad, float a2_rad );

  void initGoalPoints();
  void moveToNextGoalPoint( int next_goal_point_idx );
};

