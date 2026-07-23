#pragma once

#include <Motor/Gim6010/gim6010.h>
#include <zygo/physics/phys_consts.h>
#include <zygo/physics/joint/joint_limits.h>
#include "../robot_dog_config.h"

using namespace zygo;


// STM32 implementation of the leg actuator backend: three GIM6010 motors
// on a CAN bus. Hides everything hardware-specific from the shared code:
//   - encoder snapshot + freshness check;
//   - actuator <-> model joint frame conversion (the knee actuator is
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

    // false = the leg exists in code but has no hardware yet:
    // commands are swallowed, readJointAnglesRad() returns the last commanded pose.
    bool enabled = true;
  };

  using Motor = Gim6010;

private:
  bool enabled;

  // per-motor copies of the actuator configs (velocities, torques, angle ranges)
  MotorConfig cfg0; // abduction
  MotorConfig cfg1; // hip
  MotorConfig cfg2; // knee

  phys::JointLimits lim0; // for the command-range asserts, built from cfg0
  phys::JointLimits lim1;
  phys::JointLimits lim2;

  Gim6010 motor0; // abduction
  Gim6010 motor1; // hip
  Gim6010 motor2; // knee

  phys::JointAngles last_commanded_q; // also serves as the "encoder" of a disabled leg

public:
  LegActuatorsGim( Setup const& setup, RobotDogConfig const& config );

  bool isEnabled() const { return enabled; }

  void init();                          // reset -> limits -> encoder index -> position mode -> closed loop -> zero pose
  void update( Real dt ) { (void)dt; }  // the real motors run by themselves

  // Current joint angles (model frame of LegKinematics).
  // Returns false if the encoder data is older than MAX_ENCODER_AGE_MS.
  bool readJointAnglesRad( phys::JointAngles& q );

  // Command all three joints at once.
  void setJointAnglesRad( phys::JointAngles const& q );

  bool waitForTargetAngles(); // blocking

  Motor& abduction () { return motor0; }
  Motor& hip       () { return motor1; }
  Motor& knee      () { return motor2; }

  MotorConfig const& abductionConfig () const { return cfg0; }
  MotorConfig const& hipConfig       () const { return cfg1; }
  MotorConfig const& kneeConfig      () const { return cfg2; }

private:
  static phys::JointAngles actuatorToJointRad( Real a0_rad, Real a1_rad, Real a2_rad );
  static void jointToActuatorRad( phys::JointAngles const& q, Real& a0_rad, Real& a1_rad, Real& a2_rad );
};
