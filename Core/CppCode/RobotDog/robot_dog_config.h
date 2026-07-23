#pragma once

#include "leg_kinematics.h"
#include <zygo/math/vector/vec3.h>

using namespace zygo;


// One physical actuator: dynamics + allowed angle range.
struct MotorConfig
{
  Real max_velocity_deg_s;
  Real max_torque_nm;

  Real min_angle_deg;
  Real max_angle_deg;

  MotorConfig( Real max_velocity_deg_s, Real max_torque_nm, Real min_angle_deg, Real max_angle_deg )
    : max_velocity_deg_s ( max_velocity_deg_s )
    , max_torque_nm      ( max_torque_nm )
    , min_angle_deg      ( min_angle_deg )
    , max_angle_deg      ( max_angle_deg )
  {
  }
};


// All tunables of the robot in one place.
// Default-constructed config == the current robot.
struct RobotDogConfig
{
  // --- leg geometry, IK branch preferences, axis signs ---
  // (preferred_knee here is a fallback; per-leg values below win)
  LegKinematicsConfig leg_kinematics;

  // --- actuators (same set on every leg) ---
  MotorConfig abduction; // motor0
  MotorConfig hip;       // motor1
  MotorConfig knee;      // motor2

  // --- which way the knees bend ---
  KneeBend front_knee;
  KneeBend rear_knee;

  // --- leg attachment points on the body, mm ---
  Vector3 leg_origin_fl_mm;
  Vector3 leg_origin_fr_mm;
  Vector3 leg_origin_rl_mm;
  Vector3 leg_origin_rr_mm;

  RobotDogConfig()
    : abduction ( 50.0f, 10.0f, -108.0f, 105.0f )
    , hip       (120.0f,  6.0f,  -60.0f,  90.0f ) // 120 deg/s nominal, 420 max (with max voltage, without load)
    , knee      (150.0f,  6.0f, -135.0f, 135.0f )

    , front_knee ( KneeBend::BACKWARD )
    , rear_knee  ( KneeBend::BACKWARD )

    , leg_origin_fl_mm (  250.0f, -170.0f, 400.0f )
    , leg_origin_fr_mm (  250.0f,  170.0f, 400.0f )
    , leg_origin_rl_mm ( -250.0f, -170.0f, 400.0f )
    , leg_origin_rr_mm ( -250.0f,  170.0f, 400.0f )
  {
    // leg_kinematics defaults already describe the current leg:
    // hip_offset (0, 0, -60) mm, thigh 159 mm, shin 151 mm,
    // motor axis signs (+1, -1, -1), knee backward.
  }
};
