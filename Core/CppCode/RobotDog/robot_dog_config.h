#pragma once

#include "leg_kinematics.h"
#include <zygo/math/vector/vec3.h>

using namespace zygo;


// Logical joint constraints used by IK, trajectory generation and simulated hinge limits.
// These angles are q0/q1/q2 from phys::JointAngles.
struct JointConfig
{
  Real min_angle_deg;
  Real max_angle_deg;

  JointConfig( Real min_angle_deg, Real max_angle_deg );
};


// Parameters of one physical actuator.
// The encoder zero addon and CAN node id remain in the platform Setup because they are per-leg wiring/calibration data.
struct ActuatorConfig
{
  Real max_velocity_deg_s; // actuator output, after the gearbox
  Real max_torque_nm;      // actuator output torque
  Real gear_ratio;         // motor rotations / actuator-output rotation
  bool inverted;           // hardware sign correction inside Gim6010

  ActuatorConfig( Real max_velocity_deg_s, Real max_torque_nm, Real gear_ratio, bool inverted = false );
};


struct LegJointConfigs
{
  JointConfig abduction; // q0
  JointConfig hip;       // q1
  JointConfig knee;      // q2, relative to the thigh

  LegJointConfigs();
};


struct LegActuatorConfigs
{
  ActuatorConfig abduction; // a0 = q0
  ActuatorConfig hip;       // a1 = q1
  ActuatorConfig knee;      // a2 = q1 + q2

  LegActuatorConfigs();
};


// All tunables of the robot in one place.
// Default-constructed config == the current robot.
struct RobotDogConfig
{
  // --- leg geometry, IK branch preferences, axis signs ---
  // (preferred_knee here is a fallback; per-leg values below win)
  LegKinematicsConfig leg_kinematics;

  // --- logical joints and physical actuators (same set on every leg) ---
  LegJointConfigs    joints;
  LegActuatorConfigs actuators;

  // --- which way the knees bend ---
  KneeBend front_knee;
  KneeBend rear_knee;

  // --- leg attachment points on the body, mm ---
  Vector3 leg_origin_fl_mm;
  Vector3 leg_origin_fr_mm;
  Vector3 leg_origin_rl_mm;
  Vector3 leg_origin_rr_mm;

  RobotDogConfig();
};
