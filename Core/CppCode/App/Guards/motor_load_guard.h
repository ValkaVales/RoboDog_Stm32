#pragma once

#include "../robot_motors.h"


// How hard every drive has been working lately - the closest thing to a winding temperature that needs no sensor.
//
// Heat in a motor goes with the square of its current, i.e. of its torque. So every drive gets a running mean of torque^2
// over APP_MOTOR_LOAD_WINDOW_S (torque = measured |Iq| * the Kt of that drive), and its "load" is the square root of that,
// relative to the actuator's continuous torque (ActuatorConfig::cont_torque_nm): 1.0 = on average at its continuous rating.
// Short peaks are fine, that is what the rating means; a load that STAYS near 1 or above is a motor heating up.
//
// It is a load estimate, not a thermometer: the window is shorter than the real thermal time constant of the actuator
// (so it warns early and forgives early), and it knows nothing about the air around the motor.
//
// Also owns the Iq polling that the telemetry used to do (one read-only remote frame per tick, round robin): the load must be
// watched whether or not anything is being logged. The telemetry reads the same answers from motors_snapshot.
//
//   load >= APP_MOTOR_LOAD_WARN      an error line (log and screen), repeated while it lasts
//   load >= APP_MOTOR_LOAD_LIE_DOWN  RobotDog::requestLieDown() - off by default
class MotorLoadGuard
{
private:
  static const u32 IQ_REQUEST_PERIOD_MS = 2;     // one drive per control tick: every drive every 24 ms
  static const u32 SAMPLE_PERIOD_MS     = 20;
  static const u32 MAX_SAMPLE_GAP_MS    = 200;   // a longer silence is not counted as time under the last known torque
  static const u32 WARN_REPEAT_MS       = 15000;

  RobotDog&  robot;
  RobotMotor motors[MOTORS_COUNT];

  float mean_sq_torque[MOTORS_COUNT]; // (N*m)^2
  u32   last_iq_t     [MOTORS_COUNT]; // time stamp of the last Iq answer that was counted, 0 = none yet

  u32 iq_cursor          = 0;
  u32 last_iq_request_ms = 0;
  u32 last_sample_ms     = 0;

  bool warning_active = false;
  u32  last_warn_ms   = 0;

public:
  explicit MotorLoadGuard( RobotDog& robot );

  // Right before the main loop.
  void begin();

  // Every control tick, right after RobotDog::updateController().
  void update( u32 now_ms );

  float rmsTorqueNm( int motor ) const;
  float load( int motor ) const;          // 1.0 = at the continuous rating; 0 for a leg without hardware
  int   mostLoaded() const;

  RobotMotor const& motor( int index ) const { return motors[index]; }

private:
  void requestNextIq( u32 now_ms );
  void countNewSamples();
};
