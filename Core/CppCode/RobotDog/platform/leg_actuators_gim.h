#pragma once

#include <Motor/ODrive/odrive_axis.h>
#include <zygo/physics/phys_consts.h>
#include "../robot_dog_config.h"
#include "../leg_transmission.h"
#include "Motor/ODrive/motor_state.h"

using namespace zygo;


// STM32 implementation of a leg: one ODESC abduction + two GIM6010
// on a CAN bus. Hides everything hardware-specific from the shared code:
//   - encoder snapshot + freshness check;
//   - actuator <-> logical joint conversion (the knee actuator is
//     mechanically coupled with the hip: its absolute angle = hip + knee);
//   - per-motor angle addons and the init/closed-loop sequence.
// The interface mirrors LegActuatorsSim exactly - see dog_platform.h.
class LegActuatorsGim
{
public:
  struct Setup
  {
    // Must point to a valid bus even for a disabled leg: the ODriveAxis
    // objects are constructed anyway (but never spoken to).
    MyCan* can = nullptr;

    int motor0_node_id = 0; // abduction
    int motor1_node_id = 0; // hip
    int motor2_node_id = 0; // knee

    Real motor0_angle_addon_deg = 0.0f;
    Real motor1_angle_addon_deg = 0.0f;
    Real motor2_angle_addon_deg = 0.0f;

    bool motor0_inverted = false;
    bool motor1_inverted = false;
    bool motor2_inverted = false;

    // Joint torque per ampere of Iq for each drive: N*m at the OUTPUT (after the gearbox) per ampere.
    // The torque limits from RobotDogConfig (ActuatorConfig::max_torque_nm) become current limits through THESE numbers:
    //   GIM6010-8 standard          ~0.61   measured: 2 kg at 16 cm needs 5.15 A
    //   GIM6010-8 high-torque       ~1.25   same lever, 2.51 A
    //   LA8308 KV90 + printed 9:1   ~0.83   8.27/90 * 9 without gear losses - errs toward a LOWER current
    // No usable default on purpose: with a wrong Kt a torque limit becomes a very different current limit,
    // so a leg whose Kt is left at 0 refuses to arm.
    Real motor0_kt_nm_per_a = 0.0f; // abduction
    Real motor1_kt_nm_per_a = 0.0f; // hip
    Real motor2_kt_nm_per_a = 0.0f; // knee

    // Stiffness of everything between the hip / knee MOTOR and the link it turns - the belt with its pulleys and pins,
    // the printed motor mounts - in N*m per radian at the output. 0 = rigid: no compensation.
    // Under load a link lags behind its motor by torque / stiffness, and the drive's encoder cannot see it: the leg is shorter
    // than the kinematics believes. Measured 2026-11: 5...8 mm in the stand pose, and on three legs the body corner over
    // the lifted foot came down by 20...35 mm - most of a 40 mm step.
    // With a stiffness set, every hip / knee target is sent AHEAD of the link by (torque feed-forward) / stiffness - the wind-up
    // the planned load is about to cause - and readJointAnglesRad() takes the same amount back. Everything above this class
    // keeps working with LINK angles. The telemetry shows the drives: their targets and positions include the lead.
    // One value for both drives of a leg: what can be measured is the height of the body, and that does not tell them apart.
    Real hip_knee_stiffness_nm_per_rad = 0.0f;

    // false = the leg exists in code but has no hardware yet:
    // commands are swallowed, readJointAnglesRad() returns the last commanded pose.
    bool enabled = true;
  };

  using Motor = ODriveAxis;

private:
  bool enabled;

  // Per-motor physical actuator parameters. Logical q0/q1/q2 limits belong to RobotDog_Leg / LegKinematics.
  ActuatorConfig cfg0; // abduction
  ActuatorConfig cfg1; // hip
  ActuatorConfig cfg2; // knee

  // Output torque per ampere of each drive (Setup::motorN_kt_nm_per_a).
  Real kt0, kt1, kt2;

  // Design joint limits of THIS leg (deg, from RobotDogConfig::legJoints) -- the window used to unwrap the boot-time encoder reading.
  Real q0_min_deg, q0_max_deg;
  Real q1_min_deg, q1_max_deg;
  Real q2_min_deg, q2_max_deg;

  ODriveAxis motor0; // abduction
  ODriveAxis motor1; // hip
  ODriveAxis motor2; // knee

  phys::JointAngles last_commanded_q; // also serves as the "encoder" of a disabled leg
  bool has_commanded_q = false;

  // Torque feed-forward sent with every position target, actuator frame, N*m at the output (see setTorqueFeedForwardNm()).
  LegActuatorTorques torque_ff;

  // Wind-up compensation: Setup::hip_knee_stiffness_nm_per_rad as given, and the radians of lead per N*m of feed-forward it means (0 = off).
  Real stiffness_nm_per_rad;
  Real windup_rad_per_nm;

  // Tracking watch (see monitorTracking()): since when each drive is far from its target (0 = it is not), and the last warning.
  u32 tracking_bad_since_ms[3] = { 0, 0, 0 };
  u32 tracking_last_warn_ms[3] = { 0, 0, 0 };

  // The drive the last staged call that returned false stopped at (see failedJoint()).
  int failed_joint = -1;

public:
  LegActuatorsGim( Setup const& setup, RobotDogConfig const& config, LegJointConfigs const& joints );

  bool isEnabled() const { return enabled; }

  // Gives the three drives their names for the logs: "Front Left abduction (CAN0 #2)" (ODriveAxis::setName()).
  void nameDrives( char const* leg_name );

  // 0 abduction, 1 hip, 2 knee.
  ODriveAxis&       drive( int joint )       { return joint == 0 ? motor0 : joint == 1 ? motor1 : motor2; }
  ODriveAxis const& drive( int joint ) const { return joint == 0 ? motor0 : joint == 1 ? motor1 : motor2; }

  // After one of the staged calls below returned false: which drive it stopped at - 0 abduction, 1 hip, 2 knee,
  // -1 = not one drive (a leg-wide setting, or several at once). The start-up screen and log name the drive from it.
  int failedJoint() const { return failed_joint; }

  // Staged 4-leg initialization; all methods are no-ops for disabled legs.
  bool resetHipKnee();
  bool resetAbduction();
  bool startAbductionIndexSearch();
  bool prepareForClosedLoop(); // position mode, limits, queue initial hold while IDLE
  bool requestClosedLoop();    // send commands for all 3 motors without waiting
  // After CLOSED_LOOP has been confirmed, before confirmHold(): the zero check of the hip and the knee (unwrap by whole output turns,
  // range check) on REAL positions - ODrive 0.5.6 sends 0.0 until the axis has been in closed loop once since power-up (see the .cpp).
  bool alignZerosArmed();
  bool confirmHold();          // resend hold after CLOSED_LOOP has been confirmed globally
  // Caller takes a coherent motors_snapshot first. Disabled legs are ignored.
  // quiet: no error line for the drive that fails (for a second look at something that has just been reported).
  bool checkRuntimeHealth( u32 now, bool quiet = false ) const;
  bool keepTargetsAlive();     // safe periodic keepalive, including stationary HOLD mode

  // A target of this leg is still waiting for a free TX slot (see ODriveAxis::streamAngleDeg()): its bus is not taking frames right now.
  bool hasUndeliveredTargets() const { return enabled && ( motor0.hasUndeliveredTarget() || motor1.hasUndeliveredTarget() || motor2.hasUndeliveredTarget() ); }

  // Warning only, never a fault: logs a drive that stays far from its commanded angle (a blocked joint, a drive sitting at its current limit).
  // Caller takes a coherent motors_snapshot first. leg_name is for the log line.
  void monitorTracking( u32 now, char const* leg_name );

  // After disarm(), from the fault path, periodically: sends IDLE again to every drive that does not confirm it.
  // Caller takes a coherent motors_snapshot first. Adds to the counters:
  //   out_armed  - drives whose fresh heartbeat still shows another state (the request did not get through - or was not obeyed);
  //   out_silent - drives without a fresh heartbeat (nothing is known about them).
  void retryDisarm( u32 now, int& out_armed, int& out_silent );

  // Velocity and current limits of all three drives. The current limit is each actuator's max_torque_nm from the config
  // divided by THAT drive's Kt, so a standard and a high-torque GIM get the same torque ceiling.
  bool applyArmingLimits();    // arming and the stand-up ramp: slow trajectory, ActuatorConfig::run_max_torque_nm (the knees: 7.5 of 9)
  bool applyRunLimits();       // normal operation: ActuatorConfig::max_velocity_deg_s, the same torque

  bool legacyInit();           // legacy single-leg initializer, used by manual calibration
  void update( Real dt ) { (void)dt; }  // the real motors run by themselves

  //
  bool waitForFreshEncoders( u32 timeout_ms = 1000 );
  bool holdCurrentPosition();
  void disarm();

  // Ramps from the CURRENT pose to target_q in joint space - the transmission stays consistent all the way,
  // so the knee cannot run into its stop en route.
  bool moveToJointAnglesSlowly( phys::JointAngles const& target_q, Real velocity_deg_s = 50.0f );

  // Current joint angles (model frame of LegKinematics): where the LINKS are, as far as the encoders and the planned load tell.
  // Returns false if the encoder data is older than MAX_ENCODER_AGE_MS.
  bool readJointAnglesRad( phys::JointAngles& q );

  // Command all three joints at once. Each target carries the current torque feed-forward.
  bool setJointAnglesRad( phys::JointAngles const& q );

  // The torques the three drives produce right now, N*m at the output: their last measured Iq times their Kt.
  // The SIGN is the drive's own: whether its positive current pushes the actuator angle up or down depends on how the motor
  // was calibrated, not only on Setup::motorN_inverted (in the logs of November 2026 it differs drive by drive) - the caller
  // finds it against a known load (see LegCalibrationController). Iq comes in only when asked for: on the robot MotorLoadGuard
  // asks every drive every 24 ms. False for a disabled leg, or when any of the three answers is older than max_age_ms.
  // Caller takes a coherent motors_snapshot first.
  bool readDriveTorquesNm( LegActuatorTorques& out_tau, u32 max_age_ms ) const;

  // Torque feed-forward for the position targets: N*m at the actuator OUTPUT, actuator frame (a0, a1, a2 - see LegTransmission).
  // Only stored; it leaves with the next setJointAnglesRad() or keepTargetsAlive(), whichever comes first -
  // and with it the wind-up lead of the hip and knee targets, which follows the same torque.
  // Each value is clamped to FF_MAX_TORQUE_FRACTION of that actuator's max_torque_nm.
  void setTorqueFeedForwardNm( LegActuatorTorques const& tau );
  LegActuatorTorques const& torqueFeedForwardNm() const { return torque_ff; }

  // The pose last sent to the drives; false until anything has been sent.
  bool lastCommandedJointAnglesRad( phys::JointAngles& q ) const { q = last_commanded_q; return has_commanded_q; }

  bool waitForTargetAngles(); // blocking

  Motor& abduction () { return motor0; }
  Motor& hip       () { return motor1; }
  Motor& knee      () { return motor2; }

  Motor const& abduction () const { return motor0; }
  Motor const& hip       () const { return motor1; }
  Motor const& knee      () const { return motor2; }

  ActuatorConfig const& abductionConfig () const { return cfg0; }
  ActuatorConfig const& hipConfig       () const { return cfg1; }
  ActuatorConfig const& kneeConfig      () const { return cfg2; }

  // Output torque per ampere of the abduction / hip / knee drive (Setup::motorN_kt_nm_per_a): what turns a measured Iq into N*m.
  Real abductionKtNmPerA () const { return kt0; }
  Real hipKtNmPerA       () const { return kt1; }
  Real kneeKtNmPerA      () const { return kt2; }

private:
  bool homeAbduction();
  bool applyLimits( bool arming );

  // How far a hip / knee drive is sent ahead of its link while it carries this feed-forward torque.
  Real windupRad( Real torque_ff_nm ) const;

  // Drive targets (actuator frame) for the LINK pose q under the current feed-forward.
  LegActuatorAngles driveAnglesFor( phys::JointAngles const& q ) const;

  static bool encoderIsFresh( u32 now, MotorState const& m );
};
