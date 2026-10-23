#pragma once

#include <Motor/Gim6010/gim6010.h>
#include <zygo/physics/phys_consts.h>
#include "../robot_dog_config.h"
#include "../leg_transmission.h"
#include "MotorState/motor_state.h"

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
    // Must point to a valid bus even for a disabled leg: the Gim6010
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

    // false = the leg exists in code but has no hardware yet:
    // commands are swallowed, readJointAnglesRad() returns the last commanded pose.
    bool enabled = true;
  };

  using Motor = Gim6010;

private:
  bool enabled;

  // Per-motor physical actuator parameters. Logical q0/q1/q2 limits belong to RobotDog_Leg / LegKinematics.
  ActuatorConfig cfg0; // abduction
  ActuatorConfig cfg1; // hip
  ActuatorConfig cfg2; // knee

  // Design joint limits of THIS leg (deg, from RobotDogConfig::legJoints) -- the window used to unwrap the boot-time encoder reading.
  Real q0_min_deg, q0_max_deg;
  Real q1_min_deg, q1_max_deg;
  Real q2_min_deg, q2_max_deg;

  Gim6010 motor0; // abduction
  Gim6010 motor1; // hip
  Gim6010 motor2; // knee

  phys::JointAngles last_commanded_q; // also serves as the "encoder" of a disabled leg

public:
  LegActuatorsGim( Setup const& setup, RobotDogConfig const& config, LegJointConfigs const& joints );

  bool isEnabled() const { return enabled; }

  // Staged 4-leg initialization; all methods are no-ops for disabled legs.
  bool resetHipKnee();
  bool resetAbduction();
  bool startAbductionIndexSearch();
  bool prepareForClosedLoop(); // position mode, limits, unwrap hip/knee, queue initial hold while IDLE
  bool requestClosedLoop();    // send commands for all 3 motors without waiting
  bool confirmHold();          // resend hold after CLOSED_LOOP has been confirmed globally
  bool keepTargetsAlive();     // safe periodic keepalive, including stationary HOLD mode

  bool legacyInit();           // legacy single-leg initializer, used by manual calibration
  void update( Real dt ) { (void)dt; }  // the real motors run by themselves

  //
  bool waitForFreshEncoders( u32 timeout_ms = 1000 );
  bool holdCurrentPosition();
  void disarm();

  // Ramps from the CURRENT pose to target_q in joint space - the transmission stays consistent all the way,
  // so the knee cannot run into its stop en route.
  bool moveToJointAnglesSlowly( phys::JointAngles const& target_q, Real velocity_deg_s = 50.0f );

  // Current joint angles (model frame of LegKinematics).
  // Returns false if the encoder data is older than MAX_ENCODER_AGE_MS.
  bool readJointAnglesRad( phys::JointAngles& q );

  // Command all three joints at once.
  bool setJointAnglesRad( phys::JointAngles const& q );

  bool waitForTargetAngles(); // blocking

  Motor& abduction () { return motor0; }
  Motor& hip       () { return motor1; }
  Motor& knee      () { return motor2; }

  ActuatorConfig const& abductionConfig () const { return cfg0; }
  ActuatorConfig const& hipConfig       () const { return cfg1; }
  ActuatorConfig const& kneeConfig      () const { return cfg2; }

private:
  bool homeAbduction();

  static bool encoderIsFresh( u32 now, MotorState const& m );
};
