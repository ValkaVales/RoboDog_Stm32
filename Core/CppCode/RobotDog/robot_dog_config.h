#pragma once

#include "leg_kinematics.h"
#include "dog_consts.h"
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


// Parameters of one physical actuator, all at the OUTPUT of the gearbox.
// The encoder zero addon and CAN node id remain in the platform Setup because they are per-leg wiring/calibration data.
//
// The torque-speed curve is the datasheet one and has TWO branches:
//
//   voltage limited (back-EMF)  tau = stall_torque_nm * ( 1 - w / no_load_speed_deg_s )
//   current limited (driver)    tau = max_torque_nm
//
//   tau(w) = min( max_torque_nm, stall_torque_nm * ( 1 - w / no_load_speed_deg_s ) )
//
// i.e. a flat top up to the corner speed, then a straight droop to zero at no-load.
// Setting stall_torque_nm == max_torque_nm collapses this back to the plain linear model.
//
// WHAT SCALES WITH WHAT, when the battery changes:
//   no_load_speed_deg_s  and  stall_torque_nm   scale with the BUS VOLTAGE;
//   max_torque_nm  does NOT - it is the driver current limit, tau = Kt * I_max.
//
// max_velocity_deg_s is a SEPARATE number and must stay clearly below no_load_speed_deg_s.
// It is the fastest the controller is allowed to ASK for; at the no-load speed the
// available torque is exactly zero, so a command issued there could never be reached
// under any load. These two used to be the same field, which is why the sim was weak.
struct ActuatorConfig
{
  Real max_velocity_deg_s;  // command ceiling
  Real no_load_speed_deg_s; // curve: speed at zero torque, at the design bus voltage
  Real max_torque_nm;       // curve: current-limited peak torque (the flat top), short bursts
  Real stall_torque_nm;     // curve: the voltage-limited line extrapolated down to zero speed
  Real cont_torque_nm;      // thermally sustainable torque; not enforced - on the robot the RMS torque is watched against it (MotorLoadGuard)
  Real run_max_torque_nm;   // the current limit set in the drive (LegActuatorsGim: the stand-up ramp and after it);
                            // = max_torque_nm unless lowered (the knees: a fuse for the belts, see the .cpp)
  Real gear_ratio;         // motor rotations / actuator-output rotation

  ActuatorConfig(
      Real max_velocity_deg_s
    , Real no_load_speed_deg_s
    , Real max_torque_nm
    , Real stall_torque_nm
    , Real cont_torque_nm
    , Real gear_ratio
  );

  // Speed below which the driver current limit binds and the full max_torque_nm is available.
  Real cornerSpeedDegS() const;
};


struct LegJointConfigs
{
  JointConfig abduction; // q0
  JointConfig hip;       // q1
  JointConfig knee;      // q2, relative to the thigh

  LegJointConfigs( JointConfig const& abduction, JointConfig const& hip, JointConfig const& knee );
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

  // --- logical joint limits ---
  // A joint's range depends on where its leg sits on the body:
  //   abduction - left / right: a leg cannot swing far INWARD, under the body;
  //   hip       - front / rear;
  //   knee      - the same on every leg.
  // legJoints() assembles the set for one leg.
  JointConfig abduction_left;
  JointConfig abduction_right;
  JointConfig hip_front;
  JointConfig hip_rear;
  JointConfig knee;

  // --- physical actuators (same set on every leg) ---
  LegActuatorConfigs actuators;

  // --- which way the knees bend ---
  KneeBend front_knee;
  KneeBend rear_knee;

  // --- foot ---
  // Radius of the foot sphere.
  // ONE value feeds both the drawn shape and the physics contact sphere, so they can no longer drift apart.
  // The IK foot target is the CENTER of this sphere, so this radius is also the offset between the commanded foot point and the ground.
  Real foot_radius_mm;
  Vector3 startup_stand_foot_m; // neutral foot center in each leg's local frame (metres)

  // --- leg attachment points on the body, mm ---
  Vector3 leg_origin_fl_mm;
  Vector3 leg_origin_fr_mm;
  Vector3 leg_origin_rl_mm;
  Vector3 leg_origin_rr_mm;

  // --- gravity feed-forward (see RobotDog::updateGravityFeedForward()) ---
  // The weight is split evenly between the standing legs, each leg turns its share into actuator torques
  // for its COMMANDED pose, and those go to the drives together with the position target.
  // The position loops then only correct the remainder instead of sagging under the whole robot.
  Real body_mass_kg;       // the whole robot as the feet feel it: trunk, legs, battery
  Real gravity_ff_scale;   // 0 = off, 1 = the full static weight; in between - for a careful first try
  Real gravity_ff_ramp_s;  // fade-in / fade-out time: a mode change never steps a torque into the joints

  // Centre of mass in the body DESIGN frame (the frame of leg_origin_*_mm), mm; only x and y matter.
  // 0, 0 = the middle between the four hips. If the rear legs keep sagging a little more than the front ones, the CoM is behind: make x negative.
  // Two things use it:
  //   - the gravity feed-forward: the weight split between the feet;
  //   - the gaits and the leg calibration: every foot target is moved by (x, y), so the body stands centred on its centre of mass instead
  //     of on the middle between the hips, and the shift away from a lifted foot (SAFE_SWAY_*) is counted from there.
  //     x = -20: the feet 20 mm back, the body 20 mm forward over them. Hold and the stand pose itself stay where they were.
  // The logs of 2026-11-19/20 (both floors, the leg calibration): the rear-leg lifts kept only 15...26 mm inside the support triangle,
  // the front ones 46...53 mm; that fits a centre of mass about 30 mm behind the middle and 0...5 mm to the right.
  // -20 then balanced the lifts by the drive currents (2026-11-20), but the scale says ~-6 (10.2 kg front, 10.6 rear) and the currents
  // depend on the Kt of the high-resistance rear hips (each 0.1 N*m/A moves that estimate by ~5 mm); -10 felt right on the robot.
  Real com_x_mm;
  Real com_y_mm;

  // Walking: a leg takes its load over the first this-much of its stance and gives it away over the last this-much (0..0.5).
  // The swing gets nothing - a support torque on a lifted foot would kick it into the ground.
  Real gravity_ff_stance_ramp;

  // Gaits only (RobotDog's gait update, LegKinematics::keepKneeBent()): a foot target that would leave the knee straighter than this
  // is pulled toward the hip until it does not. With the foot ahead of the hip the load folds the knee the usual way, so a small
  // minimum will do there; with the foot well behind it the load STRAIGHTENS the knee (walk-fast, 2026-11-20/21: the front legs at
  // the back of every stride went straight and a little past it, even with 5 deg commanded), so the minimum there is larger.
  // Both <= 0: off.
  Real gait_min_knee_bend_deg;      // the foot under or ahead of the hip
  Real gait_min_knee_bend_back_deg; // the foot behind the hip (from 10 deg of the leg's tilt back on; blended before that)
  Real gait_knee_bend_soft_deg; // the pull starts this many degrees before it (softly) - see keepKneeBent()

  // After a gait has stopped in HOLD, every foot in turn is lifted by this much and put down again at its stand point, the body moved
  // away from it first (RobotDog::FootResettle): the feet no longer push against each other through the floor. About 9.5 s.
  // The corner of a lifted foot sinks by 1...4 mm (the leg calibration), so the foot itself leaves the floor by that much less.
  // <= 0: off - the robot stays where the stop left its feet, as before.
  Real hold_resettle_lift_m;

  // --- soft landing after a run-time fault (see RobotDog::startFaultLanding()) ---
  // A fault used to switch all twelve drives to IDLE at once: 22 kg fell from the full standing height.
  // Now the legs that still obey first lower the body - the feet are pulled up towards it - and only then the drives are released.
  // Only for a robot that was up and running: a failed start-up is disarmed at once, as before.
  // The same way down serves a lie down that was asked for (RobotDog::requestLieDown()); with this off, that one too releases the drives at once.
  bool fault_landing_enabled;

  // Where the feet end up, leg frame, metres (the stand is startup_stand_foot_m.z = -0.338).
  // Ideally the height at which the belly already rests on the floor: the drives are then released with nothing left to fall.
  // If the belly touches earlier, the feet simply leave the floor; if it never does, the robot ends in a deep crouch and drops the rest.
  // With the foot under the hip a front thigh reaches its -60 deg limit only at -0.158, so what limits the depth is the torque:
  // about 7.0 N*m per hip / knee motor at -0.20 with the foot under the hip (54 N per leg),
  // more when it is not - see fault_landing_max_load, which may stop the descent a little earlier.
  Real fault_landing_foot_z_m;

  Real fault_landing_speed_m_s;   // how fast the body comes down (average; the profile is smooth, so the peak is 1.5 times this)

  // The body may also move over the planted feet on its way down: forward / backward by up to this much, sideways by up to half of it, metres.
  // Along the body it buys depth: a front foot that happens to be behind its hip (the end of its stance) stops the descent early -
  // the thigh cannot lean back any further - and in the worst phase of a walk the body would come down by 80 mm instead of 140.
  // Sideways it evens out the load: the gait's body sway is taken back (the body returns to the middle), so no side carries
  // most of the weight in the deep crouch.
  // Used only while all four legs follow. 0 = straight down only.
  Real fault_landing_max_shift_m;

  // The crouch stops where HOLDING it would take more than this share of a drive's max_torque_nm (the worst joint of the worst leg).
  // The deep crouch is the most torque this robot is ever asked for, and the landing is not worth a skipped belt.
  // 0.85 = 7.65 N*m on the hip / knee drives. <= 0: no such limit, always as deep as the legs can fold.
  Real fault_landing_max_load;

  Real fault_landing_settle_s;    // at the bottom: the gravity feed-forward fades out over this time, then the drives go IDLE

  RobotDogConfig();

  // Joint limits of one leg. Returned by value: the leg and its actuators copy what they need in their constructors.
  LegJointConfigs legJoints( DogLegId leg ) const;
};
