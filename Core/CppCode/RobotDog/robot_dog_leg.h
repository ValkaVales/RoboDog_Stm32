#pragma once

#include "dog_platform.h"
#include "leg_kinematics.h"
#include "robot_dog_config.h"
#include <vector>

using namespace zygo;


class RobotDog_Leg
{
public:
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
  Vector3 leg_origin_body_mm;

  // Platform actuator backend: simulated joint motors on PC, GIM6010 over CAN on stm32.
  LegActuators actuators;

  phys::JointLimits lim0; // abduction
  phys::JointLimits lim1; // hip
  phys::JointLimits lim2; // knee

  //
  LegKinematics leg_kinematics;

  std::vector<GoalPoint> goal_points;
  int prev_goal_point_idx;
  bool was_moved_to_first_goal_point;

public:
  RobotDog_Leg(
      LegActuators::Setup const& actuators_setup
    , RobotDogConfig const& config
    , Vector3 const& leg_origin_body_mm
    , KneeBend knee_bend
    );

  void init();

  LegActuators      & motors()       { return actuators; }
  LegActuators const& motors() const { return actuators; }

  LegActuators::Motor& abduction () { return actuators.abduction(); }
  LegActuators::Motor& hip       () { return actuators.hip(); }
  LegActuators::Motor& knee      () { return actuators.knee(); }

  Vector3 const& legOriginBodyMm() const { return leg_origin_body_mm; }

  LegKinematics const& kinematics() const { return leg_kinematics; }

  std::vector<GoalPoint> const& goalPoints() const { return goal_points; }

  bool isActive() const { return actuators.isEnabled(); }

  // Reads the current foot point in the local coordinate system used by IK.
  // Returns false when feedback from an active hardware leg is unavailable.
  bool readFootPosition( Vector3& out_local_pos_m );

  // Two-step foot command.
  // It lets multi-leg controllers calculate every target first and only then send commands,
  // avoiding a partial update when IK or feedback fails on one of the legs.
  bool calcJointAnglesForFootTarget(
    Vector3 const& target_local_pos_m,
    phys::JointAngles& out_q
  );

  void setJointAnglesRad( phys::JointAngles const& q );

  //
  bool moveFootTo( Vector3 const& target_local_pos_m ); // returns false, if can NOT move
  bool waitForAllMotorsTargetAngle();

  // Gently moves each joint to both mechanical stops, measures the achievable range in the CURRENT reference frame (zero remains unchanged),
  // indents by margin_deg and stores the result in lim0/lim1/lim2 and in the kinematics.
  // Returns false if at least one joint is not calibrated (in this case, the limits remain unchanged).
  // Requires a closed loop and a valid zero (after init()).
  // Start with the FREE leg.
  // Implemented ONLY in the stm32 build (robot_dog_leg_calibration.cpp); do not call it on PC.
  bool calibrateJointLimits( Real margin_deg = 3.0f );

  // Soft zero calibration of the shin ONLY.
  // Finds both mechanical shin stops, converts them to a relative knee angle q2 based on the current femur angle,
  // declares the midpoint as the new shin zero, logs the offset, and moves the leg to q1 = 0, q2 = 0.
  // Requires a closed loop (after init()) and a freely hanging leg -- it will move.
  // Stm32 build only (robot_dog_leg_calibration.cpp).
  bool calibrateShinZero( Real margin_deg = 3.0f );

  //
  void update( Real dt );
  void processGoalPoints();

private:
  static LegKinematicsConfig makeKinematicsConfig( RobotDogConfig const& config, KneeBend knee_bend );

  void initGoalPoints();
  void moveToNextGoalPoint( int next_goal_point_idx );
};
