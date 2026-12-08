#pragma once

#include "RobotDog/robot_dog.h"
#include "Motor/ODrive/motor_state.h"


// The twelve drives in one fixed order - FL a/h/k, FR a/h/k, RL a/h/k, RR a/h/k - with what is needed to read them:
// for everything that walks over all of them (the telemetry rows, the motor load guard).
struct RobotMotor
{
  ODriveAxis*    drive          = nullptr;
  char const* name           = "";    // "FL_A", "RR_K", ...
  float       kt_nm_per_a    = 0.0f;  // output torque per ampere of THIS drive (robot_wiring.cpp)
  float       cont_torque_nm = 0.0f;  // what the actuator sustains thermally (RobotDogConfig, ActuatorConfig::cont_torque_nm)

  // The drive's slot in motors[] / motors_snapshot[]; false for a leg without hardware.
  bool slot( unsigned& out_slot ) const
  {
    out_slot = drive ? drive->motorId() : MOTORS_COUNT;
    return out_slot < MOTORS_COUNT;
  }
};

void listRobotMotors( RobotDog& robot, RobotMotor out[MOTORS_COUNT] );
