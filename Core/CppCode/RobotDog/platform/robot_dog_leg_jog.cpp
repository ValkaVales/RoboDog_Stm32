#include "../robot_dog_leg.h"
//#include "main.h"                     // HAL_GetTick / HAL_Delay
//#include <zygo/math/common/scalar.h>
#include <MotorState/motor_state.h>
#include <cmath>

// ----------------------------------------------------------------- Free jog / pose readout

static bool encoderIsFreshFor( u32 now, MotorState const& m, u32 max_age_ms )
{
  return m.encoder.last_t != 0
      && (now - m.encoder.last_t) <= max_age_ms
      && std::isfinite( m.encoder.pos );
}

bool RobotDog_Leg::jogFree( FreeJogParams const& params )
{
  logg( "RobotDog_Leg::jogFree()" );

  if ( !actuators.isEnabled() )
  {
    DOG_LOG_ERR( "jogFree: leg has no hardware" );
    return false;
  }

  if ( !std::isfinite( params.report_threshold_deg ) || params.report_threshold_deg <= 0.0f )
  {
    DOG_LOG_ERR( "jogFree: bad report_threshold_deg" );
    return false;
  }

  Gim6010& abduction = actuators.abduction();
  Gim6010& hip       = actuators.hip();
  Gim6010& knee      = actuators.knee();

  // ------------------------------- 1. Everything goes limp.
  DOG_LOG( "=============================================================" );
  DOG_LOG( "jogFree: releasing all three motors -- THE LEG WILL DROP, keep it on the stand" );

  bool released = true;
  if ( !abduction.setStateIdle() ) released = false;   // blocking: waits for the heartbeat
  if ( !hip      .setStateIdle() ) released = false;
  if ( !knee     .setStateIdle() ) released = false;

  if ( !released )
  {
    DOG_LOG_ERR( "jogFree: at least one axis did NOT confirm IDLE -- firing the request again and bailing out" );
    actuators.disarm();
    return false;
  }

  DOG_LOG( "jogFree: motors are free. Move the leg by hand." );
  DOG_LOG( "addons:  q0 %0.2f   a1 %0.2f   a2 %0.2f deg   (angles below are in THESE frames)",
           abduction.angleAddonDeg(), hip.angleAddonDeg(), knee.angleAddonDeg() );
  DOG_LOG( "         q0      q1      q2   |      a2   |  motor turns" );
  DOG_LOG( "=============================================================" );

  // ------------------------------- 2. Watch and report.
  const u32 TICK_MS          =  20;
  const u32 MAX_ENCODER_AGE  = 100;
  const Real STILL_TICK_DEG  = 0.2f;   // tick-to-tick motion below this counts as "not moving"
  const Real DIRTY_DEG       = 0.5f;   // below this the pose has not really changed since the report

  MotorState const& m0 = motors_snapshot[abduction.motorId()];
  MotorState const& m1 = motors_snapshot[hip      .motorId()];
  MotorState const& m2 = motors_snapshot[knee     .motorId()];

  const u32 t0 = HAL_GetTick();

  Real reported[3] = { 0.0f, 0.0f, 0.0f };
  Real prev    [3] = { 0.0f, 0.0f, 0.0f };
  bool has_prev     = false;
  bool has_reported = false;

  u32 last_report_t  = 0;
  u32 still_since    = 0;
  u32 last_stale_log = 0;

  while ( params.duration_ms == 0 || (HAL_GetTick() - t0) < params.duration_ms )
  {
    HAL_Delay( TICK_MS );

    takeAllMotorsSnapshot();
    const u32 now = HAL_GetTick();

    if ( !encoderIsFreshFor( now, m0, MAX_ENCODER_AGE )
      || !encoderIsFreshFor( now, m1, MAX_ENCODER_AGE )
      || !encoderIsFreshFor( now, m2, MAX_ENCODER_AGE ) )
    {
      if ( now - last_stale_log > 1000 )   // do not flood the log
      {
        last_stale_log = now;
        DOG_LOG_ERR( "jogFree: stale encoder data, ages %lu %lu %lu ms",
                     now - m0.encoder.last_t, now - m1.encoder.last_t, now - m2.encoder.last_t );
      }
      continue;
    }

    // q0 and a1 come straight from the drives; q2 is relative: q2 = a2 - a1.
    const Real q0_deg = abduction.curPosDeg( false );
    const Real a1_deg = hip      .curPosDeg( false );
    const Real a2_deg = knee     .curPosDeg( false );
    const Real q2_deg = a2_deg - a1_deg;

    const Real cur[3] = { q0_deg, a1_deg, q2_deg };

    // --- is the leg standing still right now?
    Real tick_delta = 0.0f;
    if ( has_prev )
    {
      for ( int i = 0; i < 3; ++i )
        tick_delta = max2( tick_delta, Real(fabsf( cur[i] - prev[i] )) );
    }

    for ( int i = 0; i < 3; ++i )
      prev[i] = cur[i];

    if ( has_prev && tick_delta < STILL_TICK_DEG )
    {
      if ( still_since == 0 )
        still_since = now;
    } else
    {
      still_since = 0;
    }

    has_prev = true;

    // --- how far has it moved since the last printed line?
    Real change = 0.0f;
    if ( has_reported )
    {
      for ( int i = 0; i < 3; ++i )
        change = max2( change, (Real)fabsf( cur[i] - reported[i] ) );
    }

    const bool rate_ok = (now - last_report_t) >= params.min_report_interval_ms;
    const bool moved   = !has_reported || change >= params.report_threshold_deg;
    const bool settled = has_reported
                      && params.settle_ms > 0
                      && change >= DIRTY_DEG
                      && still_since != 0
                      && (now - still_since) >= params.settle_ms;

    if ( !rate_ok || (!moved && !settled) )
      continue;

    DOG_LOG( "%s  %7.2f %7.2f %7.2f  |  %7.2f  |  %8.3f %8.3f %8.3f",
             settled ? "settled" : "       ",
             q0_deg, a1_deg, q2_deg, a2_deg,
             m0.encoder.pos, m1.encoder.pos, m2.encoder.pos );

    for ( int i = 0; i < 3; ++i )
      reported[i] = cur[i];

    has_reported  = true;
    last_report_t = now;
  }

  DOG_LOG( "jogFree: finished, motors are still IDLE" );
  return true;
}

