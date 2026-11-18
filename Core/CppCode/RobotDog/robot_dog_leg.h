#pragma once

#include "dog_platform.h"
#include "leg_kinematics.h"
#include "leg_transmission.h"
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

  struct FreeJogParams
  {
    Real report_threshold_deg;    // report once the leg has moved this far since the last report
    u32  min_report_interval_ms;  // rate limit: never print more often than this
    u32  settle_ms;              // after motion stops, print the settled pose once; 0 disables
    u32  duration_ms;            // 0 = run forever (power-cycle to leave)

    FreeJogParams();
  };

  struct HipZeroCalibParams
  {
    // KNOWN hip angle q1 at the MIDDLE of the mechanical travel, measured once by hand (or taken from CAD).
    // Leave it NAN for the first, MEASURING run: the zero is then not touched, the leg is only parked at the mid so you can put a protractor on it.
    Real q1_at_mid_deg;

    // Nominal mechanical travel of the hip between its stops. <= 0 disables the check.
    Real expected_span_deg;
    Real span_tolerance_deg;

    Real stop_repeat_tol_deg;   // each stop is probed twice
    Real max_zero_shift_deg;    // how far the new zero may sit from the current one; <= 0 disables
    Real max_knee_drift_deg;    // q2 must stay constant while the hip sweeps
    Real margin_deg;            // indent from the stops for the new software limits
    bool release_motors_on_abort;

    HipZeroCalibParams();
  };

  struct ShinZeroCalibParams
  {
    // Nominal mechanical travel of the shin between its stops.
    // Measure it ONCE on a demonstrably clean robot (see below) and hard-code it here - from then on it is the guard.
    // <= 0 disables the check: first, measuring run only.
    Real expected_span_deg;
    Real span_tolerance_deg;

    // Each stop is probed twice. A larger disagreement means we hit something compliant -- debris, a cable, a zip tie -- not hard metal.
    Real stop_repeat_tol_deg;

    // How far the new zero may sit from the current one.
    // Catches the case where BOTH stops moved the same way, which leaves the span looking correct.
    // <= 0 disables it: for the very first calibration, when the addon is still junk.
    Real max_zero_shift_deg;

    // The hip must stand still: a2 = q1 + q2, so any hip sag goes straight into the result.
    Real max_hip_drift_deg;

    Real margin_deg;   // indent from the stops for the new software limits

    // On abort, de-energize the motors so the leg can be moved by hand.
    // The leg GOES LIMP -- calibrate on a stand.
    bool release_motors_on_abort;

    ShinZeroCalibParams();
  };

private:
  char const* leg_name;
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
  int ik_clamp_count = 0;
  bool was_moved_to_first_goal_point;

  // Gravity feed-forward: the vertical load this leg carries and the actuator torques last computed for it.
  Real support_force_n = 0.0f;
  LegActuatorTorques ff_torques_nm;

public:
  RobotDog_Leg(
      char const* leg_name
    , Vector3             const& leg_origin_body_mm
    , LegActuators::Setup const& actuators_setup
    , RobotDogConfig      const& config
    , LegJointConfigs     const& joints   // this leg's own limits (RobotDogConfig::legJoints); copied, not kept by reference
    , KneeBend knee_bend
    );

  bool legacyInit();          // brings up THIS leg alone (no staged start) - for the manual calibrations in RobotDog::init()
  void initControllerData(); // prepares goal points without touching the physical motors

  char const* name() const { return leg_name; }

  LegActuators      & motors()       { return actuators; }
  LegActuators const& motors() const { return actuators; }

  LegActuators::Motor& abduction () { return actuators.abduction(); }
  LegActuators::Motor& hip       () { return actuators.hip(); }
  LegActuators::Motor& knee      () { return actuators.knee(); }

  LegActuators::Motor const& abduction () const { return actuators.abduction(); }
  LegActuators::Motor const& hip       () const { return actuators.hip(); }
  LegActuators::Motor const& knee      () const { return actuators.knee(); }

  Vector3 const& legOriginBodyMm() const { return leg_origin_body_mm; }

  LegKinematics const& kinematics() const { return leg_kinematics; }

  // Leg length trim, millimetres, + = longer (see LegKinematics::setLengthTrimM()). Every later foot target uses it;
  // the pose already commanded stays where it is until the next one.
  void setLengthTrimMm( Real trim_mm ) { leg_kinematics.setLengthTrimM( trim_mm / MILLIMETERS_IN_METER ); }
  Real lengthTrimMm() const { return leg_kinematics.lengthTrimM() * MILLIMETERS_IN_METER; }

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

  // The same for a target that may lie OUTSIDE the leg's reach - what the gait produces when the slope adaptation or the ground probe
  // reaches for ground that is further away than the leg is long (a foot stepping off the edge of a slope, a deep hollow).
  // Instead of failing, the target is pulled back along the line towards the CURRENT foot position (reachable by definition) to the
  // furthest point IK can still solve: the leg stretches as far as it can towards the target, and the robot keeps walking.
  // calcJointAnglesForFootTarget() failed there, and the controller disarmed every leg of a robot that was standing perfectly well.
  bool calcJointAnglesForReachableFootTarget(
    Vector3 const& target_local_pos_m,
    phys::JointAngles& out_q
  );

  int ikClampCount() const { return ik_clamp_count; } // how many times a target had to be pulled back

  // Every target carries the gravity feed-forward for THAT pose (see setSupportForceN()).
  bool setJointAnglesRad( phys::JointAngles const& q );

  // Vertical load this leg carries, newtons; 0 = none.
  // From now on every joint target goes to the drives together with the actuator torques that hold this load at that pose,
  // so the position loops only correct the remainder instead of sagging under the weight.
  // Takes effect at once: the torques are recomputed for the last commanded pose as well - which is all a HOLD ever sends.
  void setSupportForceN( Real fz_n );
  Real supportForceN() const { return support_force_n; }
  LegActuatorTorques const& feedForwardTorquesNm() const { return ff_torques_nm; }

  //
  bool moveFootTo( Vector3 const& target_local_pos_m ); // returns false, if can NOT move
  bool moveFootToReachable( Vector3 const& target_local_pos_m ); // see calcJointAnglesForReachableFootTarget()
  bool waitForAllMotorsTargetAngle();

  // Releases all three motors so the leg can be moved BY HAND and prints the joint angles whenever they change.
  // The leg goes LIMP and will drop - keep it on a stand.
  // Blocking. Stm32 build only.
  bool jogFree( FreeJogParams const& params = FreeJogParams() );

  // Gently moves each joint to both mechanical stops, measures the achievable range in the CURRENT reference frame (zero remains unchanged),
  // indents by margin_deg and stores the result in lim0/lim1/lim2 and in the kinematics.
  // Returns false if at least one joint is not calibrated (in this case, the limits remain unchanged).
  // Requires a closed loop and a valid zero (after init()).
  // Start with the FREE leg.
  // Implemented ONLY in the stm32 build (robot_dog_leg_calibration.cpp); do not call it on PC.
  bool calibrateJointLimits( Real margin_deg = 3.0f );

  // Soft zero calibration of the HIP only. Finds both hip stops while the knee tracks the hip so that q2 stays constant,
  // declares q1_at_mid_deg as the angle of the measured midpoint, logs the new addon and parks the leg at the middle of the hip travel.
  // MUST be run BEFORE calibrateShinZero(): the shin zero is measured as q2 = a2 - q1 and therefore rides on the hip zero.
  // Requires a closed loop (after init()) and a leg that can swing freely.
  bool calibrateHipZero( HipZeroCalibParams const& params = HipZeroCalibParams() );

  // Soft zero calibration of the shin ONLY.
  // Finds both mechanical shin stops, converts them to a relative knee angle q2 based on the current femur angle,
  // declares the midpoint as the new shin zero, logs the offset, and moves the leg to q1 = 0, q2 = 0.
  // Requires a closed loop (after init()) and a freely hanging leg -- it will move.
  // Stm32 build only (robot_dog_leg_calibration.cpp).
  bool calibrateShinZero( ShinZeroCalibParams const& params = ShinZeroCalibParams() );

  //
  void update( Real dt );
  void processGoalPoints();

private:
  static LegKinematicsConfig makeKinematicsConfig( RobotDogConfig const& config, KneeBend knee_bend );

  // Actuator torques that hold support_force_n, pushing straight down on the ground, at the joint pose q.
  LegActuatorTorques supportTorquesNm( phys::JointAngles const& q ) const;

  void initGoalPoints();
  void moveToNextGoalPoint( int next_goal_point_idx );
};

