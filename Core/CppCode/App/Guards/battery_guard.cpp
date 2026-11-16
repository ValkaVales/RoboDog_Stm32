#include "battery_guard.h"
#include "../app_config.h"
#include "Dbg/dbg.h"
#include <cmath>


// A reading outside this range is not a battery these drives can run on - it is not a reading at all.
static const float PLAUSIBLE_MIN_V = 15.0f; // the GIM6010 drives do not work below this
static const float PLAUSIBLE_MAX_V = 60.0f; // ... nor survive above this


BatteryGuard::BatteryGuard( RobotDog& robot )
  : robot    ( robot )
  , lowest_v ( NAN )
{
  // One hip drive per CAN bus is enough: all twelve hang on the same battery,
  // and two readings also show a bad power connector on one side.
  probes[0] = &robot.legFL().hip();
  probes[1] = &robot.legRL().hip();

  for ( float& v : bus_v )
    v = NAN;
}

void BatteryGuard::begin()
{
  started_ms   = HAL_GetTick();
  last_poll_ms = started_ms;

  logg( "BatteryGuard: HOLD only below %.1f V, lie down below %.1f V (0 = off), each confirmed for %lu ms",
        (double)APP_BATTERY_LOW_V, (double)APP_BATTERY_CRITICAL_V, (unsigned long)APP_BATTERY_CONFIRM_MS );

  // The first answers are there by the first poll.
  for ( Gim6010* probe : probes )
    if ( probe->motorId() < MOTORS_COUNT )
      probe->requestBusVoltageCurrent();
}

// True once 'below' has held without a break for APP_BATTERY_CONFIRM_MS.
bool BatteryGuard::confirmed( bool below, bool& was_below, u32& since_ms, u32 now_ms )
{
  if ( !below )
  {
    was_below = false;
    return false;
  }

  if ( !was_below )
  {
    was_below = true;
    since_ms  = now_ms;
  }

  return now_ms - since_ms >= APP_BATTERY_CONFIRM_MS;
}

void BatteryGuard::update( u32 now_ms )
{
  if ( now_ms - last_poll_ms < POLL_PERIOD_MS )
    return;

  last_poll_ms = now_ms;

  takeAllMotorsSnapshot();

  lowest_v = NAN;

  for ( int i = 0; i < CAN_BUS_COUNT; ++i )
  {
    bus_v[i] = NAN;

    const unsigned slot = probes[i]->motorId();
    if ( slot >= MOTORS_COUNT )
      continue; // a leg without hardware

    // The answer to the request sent one period ago (see below).
    const BusState& bus = motors_snapshot[slot].bus;
    const bool fresh = bus.last_t != 0 && now_ms - bus.last_t <= FRESH_MS && std::isfinite( bus.voltage );

    if ( fresh && ( bus.voltage < PLAUSIBLE_MIN_V || bus.voltage > PLAUSIBLE_MAX_V ) )
    {
      // Not a low battery: the robot would not be running at all. The robot must not lie down because of a number like this.
      if ( !implausible_reported )
      {
        implausible_reported = true;
        logErr( "BatteryGuard: FDCAN%d drive reports %.1f V - not a possible bus voltage, ignored", i + 1, (double)bus.voltage );
      }
    }
    else if ( fresh )
    {
      bus_v[i] = bus.voltage;
      if ( !( lowest_v <= bus_v[i] ) ) // also true while lowest_v is still NAN
        lowest_v = bus_v[i];
    }

    probes[i]->requestBusVoltageCurrent();
  }

  if ( !std::isfinite( lowest_v ) )
  {
    // Nothing is known, so nothing is concluded - and a break in the readings is a break in the "stayed below" time too.
    below_low      = false;
    below_critical = false;

    if ( !no_data_reported && now_ms - started_ms >= NO_DATA_WARN_MS && cur_level == Level::UNKNOWN )
    {
      no_data_reported = true;
      logErr( "BatteryGuard: no usable bus voltage from the drives - the battery is NOT watched" );
    }
    return;
  }

  if ( cur_level == Level::UNKNOWN )
    cur_level = Level::OK;

  const float low_v      = APP_BATTERY_LOW_V;
  const float critical_v = APP_BATTERY_CRITICAL_V;

  const bool is_low      = confirmed( low_v      > 0.0f && lowest_v < low_v     , below_low     , below_low_since_ms     , now_ms );
  const bool is_critical = confirmed( critical_v > 0.0f && lowest_v < critical_v, below_critical, below_critical_since_ms, now_ms );

  if ( is_critical && cur_level != Level::CRITICAL )
  {
    cur_level = Level::CRITICAL;
    logErr( "Battery CRITICAL: %.1f V (below %.1f V) - lying down. Charge it.", (double)lowest_v, (double)critical_v );
    robot.requestLieDown( "battery" );
  }
  else if ( is_low && cur_level == Level::OK )
  {
    cur_level = Level::LOW;
    logErr( "Battery LOW: %.1f V (below %.1f V) - HOLD only from now on. Charge it.", (double)lowest_v, (double)low_v );
    robot.restrictToHold( "battery low" );
  }
}
