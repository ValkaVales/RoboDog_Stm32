#pragma once

#include "leg_kinematics.h"
#include <Motor/Gim6010/gim6010.h>
#include <vector>


class RobotDog_Leg
{
private:
  struct GoalPoint
  {
    Vector3f p;
    float duration; // TODO: use it
    float switch_dist;

    GoalPoint( Vector3f const& p, float duration, float switch_dist_mm )
      : p ( p )
      , duration ( duration )
      , switch_dist ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}

    GoalPoint( float x_mm, float y_mm, float z_mm, float duration, float switch_dist_mm )
      : p ( x_mm / MILLIMETERS_IN_METER, y_mm / MILLIMETERS_IN_METER, z_mm / MILLIMETERS_IN_METER )
      , duration ( duration )
      , switch_dist ( switch_dist_mm / MILLIMETERS_IN_METER )
    {}

    GoalPoint( Vector3f const& p0, float x_mm, float y_mm, float z_mm, float duration, float switch_dist_mm )
      : p ( x_mm / MILLIMETERS_IN_METER, y_mm / MILLIMETERS_IN_METER, z_mm / MILLIMETERS_IN_METER )
      , duration ( duration )
      , switch_dist ( switch_dist_mm / MILLIMETERS_IN_METER )
    {
      p += p0 / MILLIMETERS_IN_METER;
    }
  };

private:
  Vector3f leg_origin_world_mm;
  bool inverted_x;

  Gim6010 motor0; // abduction
  Gim6010 motor1; // hip
  Gim6010 motor2; // knee

  JointLimits lim0; // for motor0
  JointLimits lim1;
  JointLimits lim2;

  //
  LegKinematics leg_kinematics;

  std::vector<GoalPoint> goal_points;
  int prev_goal_point_idx;
  Vector3f start_point;

public:
  RobotDog_Leg(
        MyCan& can_motors
      , int motor1_node_id
      , int motor2_node_id
      , int motor3_node_id
      , Vector3f const& leg_origin_world_mm
      , bool inverted_x = false
      );

  Gim6010& abduction () { return motor0; }
  Gim6010& hip       () { return motor1; }
  Gim6010& knee      () { return motor2; }

  Gim6010 const& abduction () const { return motor0; }
  Gim6010 const& hip       () const { return motor1; }
  Gim6010 const& knee      () const { return motor2; }

  Vector3f const& legOriginWorldMm() const { return leg_origin_world_mm; }

  //void setJointTargets( float q0, float q1, float q2 );
  //void setJointTorques( float t0, float t1, float t2 );

  bool moveFootTo( Vector3f const& target_pos ); // returns false, if can NOT move

  //
  void update( float dt );
  void processGoalPoints();

private:
  void initGoalPoints();
  void moveToNextGoalPoint( int next_goal_point_idx );
};

