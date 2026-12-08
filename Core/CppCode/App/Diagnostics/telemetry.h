#pragma once

#include "RobotDog/robot_dog.h"
#include "Motor/ODrive/motor_state.h"
#include "../app_config.h"
#include "../robot_motors.h"
#include "../Guards/battery_guard.h"
#include "../Guards/motor_load_guard.h"


// Everything the main loop writes to the log UART for offline analysis. Read-only: it never commands a motor and sends nothing at all -
// the Iq and bus voltage answers it logs are asked for by the guards (MotorLoadGuard, BatteryGuard), which run with or without logging.
//
//   T,...   one row per motor every trace period (20 / 40 / 80 ms, chosen from the log baud) - APP_LOG_TRACE
//   H,...   once a second: time, mode, longest loop tick, overruns
//   Iq PEAKS once a second: the largest |Iq| of every joint and its setpoint - APP_LOG_IQ_PEAKS
//   FDCANn  every 3 s: frames and error counters of both buses - APP_LOG_BUS_ERRORS
//           plus, only when it has changed, a "FDCANn TX: ..." line: frames the TX FIFO refused, bus-off recoveries
//   V,...   once a second: bus voltage seen by one hip drive on each bus (BatteryGuard) - APP_LOG_BATTERY
//   L,...   every 5 s: load of all 12 drives, % of their continuous torque (MotorLoadGuard) - APP_LOG_MOTOR_LOAD
//
// The T / H / Iq / FDCANn row formats are unchanged from the old app.cpp, so the existing log parsers keep working;
// the V and L rows and the TX lines are new rows, not new columns.
class Telemetry
{
private:
  RobotDog& robot;
  MyCan&    can_front;
  MyCan&    can_rear;

  BatteryGuard   const& battery;
  MotorLoadGuard const& motor_load;

  RobotMotor motors[MOTORS_COUNT]; // FL a/h/k, FR a/h/k, RL a/h/k, RR a/h/k

  struct IqPeak
  {
    float measured = 0.0f;
    float setpoint = 0.0f;
    u32   samples  = 0;
  };
  IqPeak iq_peaks[MOTORS_COUNT];

  u32 trace_period_ms = 0; // 0 = sampling off (no DMA logging, or a too slow UART)
  u32 trace_seq       = 0;

  u32 last_trace_ms      = 0;
  u32 last_peaks_log_ms  = 0;
  u32 last_health_ms     = 0;
  u32 last_bus_log_ms    = 0;

  // Per CAN bus, index = MyCan::busIndex().
  u32 reported_tx_dropped[CAN_BUS_COUNT] = {};
  u32 reported_bus_offs  [CAN_BUS_COUNT] = {};

  u32 last_vbus_ms         = 0;
  u32 last_load_log_ms     = 0;

  u32 previous_enc_t[MOTORS_COUNT] = {};
  u32 previous_iq_t [MOTORS_COUNT] = {};

  u32 loop_max_us   = 0;
  u32 loop_overruns = 0;

public:
  Telemetry( RobotDog& robot, MyCan& can_front, MyCan& can_rear, BatteryGuard const& battery, MotorLoadGuard const& motor_load );

  // Picks the trace rate from the log UART and prints the format header. Call once, right before the main loop.
  void begin();

  // Once per control tick, AFTER robot.updateController(): the logged targets are then the ones just sent.
  void onTick( u32 raw_loop_us );

  // Bus counters on demand (the fault loop uses it too).
  void logBusErrors();

private:
  void sampleAllMotors();
  void logIqPeaks();
  void logTxProblems( MyCan& can );
  void logMotorLoad( u32 now_ms );
};
