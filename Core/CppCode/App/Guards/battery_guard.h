#pragma once

#include "RobotDog/robot_dog.h"
#include "Motor/ODrive/motor_state.h"


// Watches the battery and acts before the BMS does: a BMS cut-off takes the power from all twelve drives at once,
// and the robot falls from wherever it stands.
//
// The voltage is the one the drives measure themselves: one hip drive on each CAN bus is asked for it (a read-only remote frame)
// a few times a second, and the LOWER of the two readings counts - under load that is the one closer to what the drives really get.
// A level counts only after the voltage has stayed below it for APP_BATTERY_CONFIRM_MS, so a load peak does not trip it.
// Both levels latch until power-off: a battery does not recover, and the voltage that climbs back as soon as the robot stops
// walking must not let it walk again.
//
//   below APP_BATTERY_LOW_V       RobotDog::restrictToHold(): the walk is finished, the robot holds; only HOLD and "Lie down" work
//   below APP_BATTERY_CRITICAL_V  RobotDog::requestLieDown(): the body is lowered and the drives are released
//
// No answer from the drives, or a number that cannot be a battery these drives run on (outside 15...60 V - a firmware that
// answers the request with something else) = nothing is known = nothing is done. Reported once.
class BatteryGuard
{
public:
  enum class Level : u8 { UNKNOWN, OK, LOW, CRITICAL };

private:
  static const u32 POLL_PERIOD_MS  = 250;
  static const u32 FRESH_MS        = 1000; // an answer older than this is no reading
  static const u32 NO_DATA_WARN_MS = 5000;

  RobotDog& robot;
  ODriveAxis*  probes[CAN_BUS_COUNT]; // FL hip (front bus), RL hip (rear bus)

  float bus_v[CAN_BUS_COUNT];      // NAN = no fresh reading
  float lowest_v;
  Level cur_level = Level::UNKNOWN;

  u32  started_ms   = 0;
  u32  last_poll_ms = 0;

  bool below_low      = false;  u32 below_low_since_ms      = 0;
  bool below_critical = false;  u32 below_critical_since_ms = 0;

  bool no_data_reported     = false;
  bool implausible_reported = false;

public:
  explicit BatteryGuard( RobotDog& robot );

  // Right before the main loop.
  void begin();

  // Every control tick; does something only every POLL_PERIOD_MS.
  void update( u32 now_ms );

  Level level() const { return cur_level; }
  float voltage() const { return lowest_v; }                 // NAN = unknown
  float busVoltage( int bus ) const { return ( bus >= 0 && bus < CAN_BUS_COUNT ) ? bus_v[bus] : lowest_v; }

private:
  static bool confirmed( bool below, bool& was_below, u32& since_ms, u32 now_ms );
};
