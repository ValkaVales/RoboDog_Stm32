#include "../robot_dog_leg.h"
//#include "main.h"                        // HAL_GetTick / HAL_Delay
#include <Motor/ODrive/motor_state.h>


// The knee actuator drives the shin through a 1:1 belt, so a2 is the ABSOLUTE shin angle and q2 = a2 - q1.
// Whenever the hip moves, the knee must be re-commanded to q1 + q2_hold, otherwise the relative knee angle drifts by the whole hip travel and slams into a shin stop.
static const Real KNEE_FOLLOW_VELOCITY_DEG_S = 120.0f;
static const Real KNEE_FOLLOW_CURRENT_A      =   3.0f;


bool abortCalib( char const* what, ODriveAxis& hip, ODriveAxis& knee, bool release_motors, char const* reason );

// -------------------------------------------------------------------------------------------
static bool kneeFollowHip( ODriveAxis& hip, ODriveAxis& knee, Real q2_hold_deg )
{
  return knee.setAngleDeg( hip.curPosDeg( false ) + q2_hold_deg );
}

// Drives the HIP toward its stop in 'dir' (joint space) while the knee tracks it.
// Returns the hip joint angle at the stop, in the CURRENT reference frame; the zero is not touched.
// On exit both motors are in position mode, holding where they stopped.
static bool driveHipToStop(
    ODriveAxis& hip,
    ODriveAxis& knee,
    HomingConfig const& cfg,
    Real dir,
    Real q2_hold_deg,
    Real& out_stop_deg )
{
  DOG_LOG( "driveHipToStop()  dir %+0.0f  q2_hold %0.2f deg", dir, q2_hold_deg );

  const u8 hip_id  = hip .motorId();
  const u8 knee_id = knee.motorId();

  MotorState const& mh = motors_snapshot[hip_id ];
  MotorState const& mk = motors_snapshot[knee_id];

  if ( !knee.setLimitsDegSimple( KNEE_FOLLOW_VELOCITY_DEG_S, KNEE_FOLLOW_CURRENT_A )
    || !knee.setModePosition() )
  {
    DOG_LOG_ERR( "driveHipToStop: could not arm the knee follower" );
    return false;
  }

  // Soft contact: low current, velocity mode.
  if ( !hip.setLimitsDegSimple( cfg.run_velocity_limit_deg_s, cfg.push_current_A )
    || !hip.setModeVelocity() )
  {
    DOG_LOG_ERR( "driveHipToStop: could not configure velocity mode" );
    return false;
  }

  takeOneMotorSnapshot( hip_id );
  const Real start_deg = hip.curPosDeg( false );

  if ( !std::isfinite( start_deg ) || !hip.setVelocityDeg( dir * cfg.homing_velocity_deg_s ) )
  {
    DOG_LOG_ERR( "driveHipToStop: could not start motion" );
    return false;
  }

  const u32 t0 = HAL_GetTick();
  u32  stall_since        = 0;
  u32  last_iq_request_t  = 0;
  bool has_moved = false;
  bool iq_seen   = false;
  bool ok        = false;
  Real stop_deg  = start_deg;

  while ( (HAL_GetTick() - t0) < cfg.timeout )
  {
    HAL_Delay( 10 );
    const u32 now = HAL_GetTick();

    if ( now - last_iq_request_t > 10 )
    {
      hip.requestIq();
      last_iq_request_t = now;
    }

    takeOneMotorSnapshot( hip_id  );
    takeOneMotorSnapshot( knee_id );

    if ( now - mh.encoder.last_t > 50 )   // no fresh encoder data
      continue;

    const Real hip_deg = hip.curPosDeg( false );

    // The knee follows on EVERY tick - this is what keeps q2 constant.
    if ( !kneeFollowHip( hip, knee, q2_hold_deg ) )
    {
      DOG_LOG_ERR( "driveHipToStop: knee follow command FAILED" );
      break;
    }

    if ( mh.heartbeat.axis_state != (u8)ODriveAxisState::CLOSED_LOOP_CONTROL
      || mh.heartbeat.axis_error != 0
      || mk.heartbeat.axis_error != 0 )
    {
      DOG_LOG_ERR( "driveHipToStop: axis dropped.  hip state %d err 0x%08lX   knee err 0x%08lX",
                   mh.heartbeat.axis_state, mh.heartbeat.axis_error, mk.heartbeat.axis_error );
      break;
    }

    const Real traveled_deg = fabsf( hip_deg - start_deg );
    if ( traveled_deg > cfg.max_travel_deg )
    {
      DOG_LOG_ERR( "driveHipToStop: max travel exceeded, stop not found  traveled %0.2f deg", traveled_deg );
      break;
    }

    const Real velocity_deg_s = fabsf( hip.curVelocityDegPerSec( false ) );
    if ( velocity_deg_s > cfg.stall_velocity_deg_s )
      has_moved = true;

    const bool iq_is_fresh = (now - mh.iq.last_t) <= 50;
    if ( iq_is_fresh )
      iq_seen = true;

    if ( !iq_seen && (now - t0) > cfg.startup_ms )
    {
      DOG_LOG_ERR( "driveHipToStop: no Iq data from the hip" );
      break;
    }

    if ( (now - t0) < cfg.startup_ms )
      continue;

    const bool velocity_stalled = velocity_deg_s <= cfg.stall_velocity_deg_s;
    const bool current_high     = iq_is_fresh && (fabsf( mh.iq.measured ) >= cfg.stall_current_A);
    const bool is_contact       = velocity_stalled && current_high && has_moved;

    if ( !is_contact )
    {
      stall_since = 0;
      continue;
    }

    if ( stall_since == 0 )
      stall_since = now;

    if ( now - stall_since < cfg.stall_dwell_ms )
      continue;

    if ( traveled_deg < cfg.min_travel_deg )
    {
      DOG_LOG_ERR( "driveHipToStop: stalled too close to start (%0.2f deg) -- the hip is not moving", traveled_deg );
      break;
    }

    stop_deg = hip_deg;   // the stop!
    ok = true;
    break;
  }

  // Stop and hold wherever we ended up, at a low current. Never leave the hip pushing.
  bool safely_stopped = hip.stopVelocity();

  takeOneMotorSnapshot( hip_id );
  const Real hold_deg = hip.curPosDeg( false );

  safely_stopped = hip.setLimitsDegSimple( cfg.post_home_velocity_limit_deg_s, cfg.push_current_A ) && safely_stopped;
  safely_stopped = hip.setModePosition()      && safely_stopped;
  safely_stopped = hip.setAngleDeg( hold_deg ) && safely_stopped;
  safely_stopped = kneeFollowHip( hip, knee, q2_hold_deg ) && safely_stopped;

  if ( !safely_stopped )
  {
    DOG_LOG_ERR( "driveHipToStop: failed to stop/hold safely; requesting IDLE" );
    hip .requestStateIdle();
    knee.requestStateIdle();
    return false;
  }

  if ( ok )
  {
    out_stop_deg = stop_deg;
    DOG_LOG( "driveHipToStop OK:  dir %+0.0f  stop %0.2f deg", dir, stop_deg );
  }

  return ok;
}

// Ramped positional move of the hip with the knee following. Used for the pre-release between probes and for the final park.
static bool moveHipWithKneeFollow(
    ODriveAxis& hip,
    ODriveAxis& knee,
    Real target_hip_deg,
    Real q2_hold_deg,
    Real velocity_deg_s,
    Real current_A,
    u32  timeout_ms )
{
  if ( !hip .setLimitsDegSimple( 2.0f * velocity_deg_s, current_A ) || !hip .setModePosition()
    || !knee.setLimitsDegSimple( KNEE_FOLLOW_VELOCITY_DEG_S, KNEE_FOLLOW_CURRENT_A ) || !knee.setModePosition() )
  {
    return false;
  }

  const Real start_deg = hip.curPosDeg( true );
  if ( !std::isfinite( start_deg ) || !std::isfinite( target_hip_deg ) )
    return false;

  const u32  STEP_MS  = 20;
  const Real step_deg = velocity_deg_s * 0.001f * Real(STEP_MS);
  const int  steps    = 1 + (int)( fabsf( target_hip_deg - start_deg ) / step_deg );

  for ( int i = 1; i <= steps; ++i )
  {
    const Real t = Real(i) / Real(steps);

    if ( !hip.setAngleDeg( start_deg + t * (target_hip_deg - start_deg) ) )
      return false;

    takeOneMotorSnapshot( hip.motorId() );
    if ( !kneeFollowHip( hip, knee, q2_hold_deg ) )
      return false;

    dogDelayMs( STEP_MS );
  }

  bool ok = hip.waitForTargetAngle( 1.0f, 5.0f, timeout_ms );

  takeOneMotorSnapshot( hip.motorId() );
  ok = kneeFollowHip( hip, knee, q2_hold_deg ) && ok;
  ok = knee.waitForTargetAngle( 1.5f, 5.0f, timeout_ms ) && ok;
  return ok;
}

// Probes one hip stop TWICE. Real metal repeats; debris does not.
static bool probeHipStopTwice(
    ODriveAxis& hip,
    ODriveAxis& knee,
    HomingConfig const& cfg,
    Real dir,
    Real q2_hold_deg,
    Real pre_release_deg,
    Real repeat_tol_deg,
    bool release_before_first,
    Real& out_stop_deg )
{
  Real probe[2] = { 0.0f, 0.0f };

  for ( int i = 0; i < 2; ++i )
  {
    if ( i > 0 || release_before_first )
    {
      const Real cur_deg = hip.curPosDeg( true );
      if ( !std::isfinite( cur_deg )
        || !moveHipWithKneeFollow( hip, knee, cur_deg - dir * pre_release_deg, q2_hold_deg,
                                   cfg.post_home_velocity_limit_deg_s, cfg.push_current_A, 5000 ) )
      {
        DOG_LOG_ERR( "probeHipStopTwice: could not release from the stop" );
        return false;
      }
    }

    if ( !driveHipToStop( hip, knee, cfg, dir, q2_hold_deg, probe[i] ) )
    {
      DOG_LOG_ERR( "probeHipStopTwice: dir %+0.0f  probe %d: stop NOT found", dir, i + 1 );
      return false;
    }
  }

  const Real spread_deg = fabsf( probe[1] - probe[0] );
  out_stop_deg = 0.5f * ( probe[0] + probe[1] );

  DOG_LOG( "probeHipStopTwice: dir %+0.0f  probes [%0.2f  %0.2f] deg  spread %0.2f deg", dir, probe[0], probe[1], spread_deg );

  if ( spread_deg > repeat_tol_deg )
  {
    DOG_LOG_ERR( "probeHipStopTwice: dir %+0.0f  NOT repeatable (spread %0.2f > %0.2f deg) - compliant obstacle, not a hard stop", dir, spread_deg, repeat_tol_deg );
    return false;
  }

  return true;
}

// ------------------------------------------------------------------------------------------- Hip zero calibration: calibrateHipZero()
bool RobotDog_Leg::calibrateHipZero( HipZeroCalibParams const& params )
{
  DOG_LOG( "RobotDog_Leg::calibrateHipZero()" );

  if ( !actuators.isEnabled() )
  {
    DOG_LOG_ERR( "calibrateHipZero: leg has no hardware" );
    return false;
  }

  ODriveAxis& hip  = actuators.hip();
  ODriveAxis& knee = actuators.knee();

  if ( !std::isfinite( params.expected_span_deg  )
    || !std::isfinite( params.span_tolerance_deg ) || params.span_tolerance_deg  < 0.0f
    || !std::isfinite( params.stop_repeat_tol_deg) || params.stop_repeat_tol_deg < 0.0f
    || !std::isfinite( params.max_zero_shift_deg )
    || !std::isfinite( params.max_knee_drift_deg ) || params.max_knee_drift_deg  < 0.0f
    || !std::isfinite( params.margin_deg         ) || params.margin_deg          < 0.0f )
  {
    DOG_LOG_ERR( "calibrateHipZero: bad params" );
    return abortCalib( "calibrateHipZero", hip, knee, params.release_motors_on_abort, "invalid calibration parameters" );
  }

  if ( !hip.checkIsAlive() || !knee.checkIsAlive() )
    return abortCalib( "calibrateHipZero", hip, knee, false, "hip or knee is offline / in fault" );

  // ------------------------------- 1. Freeze the CURRENT relative knee angle and keep it there.
  const Real hip_start_deg  = hip .curPosDeg( true );
  const Real knee_start_deg = knee.curPosDeg( true );

  if ( !std::isfinite( hip_start_deg ) || !std::isfinite( knee_start_deg ) )
    return abortCalib( "calibrateHipZero", hip, knee, params.release_motors_on_abort, "no valid hip/knee feedback" );

  const Real q2_hold_deg = knee_start_deg - hip_start_deg;

  DOG_LOG( "calibrateHipZero: start  q1 %0.2f  a2 %0.2f  ->  holding q2 = %0.2f deg", hip_start_deg, knee_start_deg, q2_hold_deg );

  // ------------------------------- 2. Soft search profile.
  // push_current_A must be large enough to LIFT the whole leg against gravity, otherwise the sweep upward stalls in mid-air and gets reported as a stop.
  // The span guard below is what catches that, so do not run without it once you know the real span.
  HomingConfig cfg;
  cfg.detect                          = HomingDetect::BOTH;
  cfg.homing_velocity_deg_s           =  10.0f;
  cfg.push_current_A                  =   3.0f;
  cfg.stall_current_A                 =   2.4f;
  cfg.run_current_A                   =   3.0f;
  cfg.run_velocity_limit_deg_s        =  60.0f;
  cfg.post_home_velocity_limit_deg_s  =  30.0f;
  cfg.stall_velocity_deg_s            =   3.0f;
  cfg.stall_dwell_ms                  = 250;
  cfg.min_travel_deg                  =   5.0f;
  cfg.max_travel_deg                  = 200.0f;

  const Real PRE_RELEASE_DEG = 8.0f;

  // ------------------------------- 3. Both stops, each probed twice.
  Real min_stop_deg = 0.0f;
  if ( !probeHipStopTwice( hip, knee, cfg, -1.0f, q2_hold_deg, PRE_RELEASE_DEG, params.stop_repeat_tol_deg, true, min_stop_deg ) )
    return abortCalib( "calibrateHipZero", hip, knee, params.release_motors_on_abort, "LOWER hip stop is missing or not repeatable" );

  Real max_stop_deg = 0.0f;
  if ( !probeHipStopTwice( hip, knee, cfg, +1.0f, q2_hold_deg, PRE_RELEASE_DEG, params.stop_repeat_tol_deg, false, max_stop_deg ) )
    return abortCalib( "calibrateHipZero", hip, knee, params.release_motors_on_abort, "UPPER hip stop is missing or not repeatable" );

  // ------------------------------- 4. The knee must not have drifted.
  const Real q2_now_deg    = knee.curPosDeg( true ) - hip.curPosDeg( true );
  const Real knee_drift_deg = fabsf( q2_now_deg - q2_hold_deg );

  if ( knee_drift_deg > params.max_knee_drift_deg )
  {
    DOG_LOG_ERR( "calibrateHipZero: knee drifted %0.2f deg (limit %0.2f): q2 %0.2f -> %0.2f", knee_drift_deg, params.max_knee_drift_deg, q2_hold_deg, q2_now_deg );
    return abortCalib( "calibrateHipZero", hip, knee, params.release_motors_on_abort, "the knee did not follow the hip" );
  }

  const Real span_deg = max_stop_deg - min_stop_deg;
  const Real mid_deg  = 0.5f * ( min_stop_deg + max_stop_deg );

  DOG_LOG( "calibrateHipZero: stops [%0.2f .. %0.2f] deg   SPAN %0.2f   MID %0.2f deg", min_stop_deg, max_stop_deg, span_deg, mid_deg );

  if ( !std::isfinite( span_deg ) || span_deg <= 0.0f || span_deg >= 360.0f )
    return abortCalib( "calibrateHipZero", hip, knee, params.release_motors_on_abort, "span must be finite and inside (0, 360) deg" );

  if ( 2.0f * params.margin_deg >= span_deg )
    return abortCalib( "calibrateHipZero", hip, knee, params.release_motors_on_abort, "margin removes the whole measured hip range" );

  // ------------------------------- 5. Main guard: the span must match the mechanics.
  if ( params.expected_span_deg > 0.0f )
  {
    const Real span_error_deg = span_deg - params.expected_span_deg;

    if ( fabsf( span_error_deg ) > params.span_tolerance_deg )
    {
      DOG_LOG_ERR( "calibrateHipZero: SPAN MISMATCH  measured %0.2f, expected %0.2f +-%0.2f (off by %+0.2f deg)", span_deg, params.expected_span_deg, params.span_tolerance_deg, span_error_deg );

      DOG_LOG_ERR( span_error_deg < 0.0f
        ? "  travel is SHORTER than it should be - something is blocking the thigh, or push_current_A is too low to lift the leg"
        : "  travel is LONGER than it should be - a stop was missed" );

      return abortCalib( "calibrateHipZero", hip, knee, params.release_motors_on_abort, "measured hip span does not match the mechanics" );
    }
  } else
  {
    DOG_LOG_ERR( "calibrateHipZero: span check DISABLED. Measured %0.2f deg - put this into HipZeroCalibParams::expected_span_deg and never run without the check again.", span_deg );
  }

  // ------------------------------- 6. Measuring run: park at the mid, change NOTHING.
  if ( !std::isfinite( params.q1_at_mid_deg ) )
  {
    const bool parked = moveHipWithKneeFollow( hip, knee, mid_deg, q2_hold_deg, 20.0f, cfg.run_current_A, 12000 );

    DOG_LOG( "=============================================================" );
    DOG_LOG( "calibrateHipZero: MEASURING RUN. Zero NOT changed." );
    DOG_LOG( "The hip is parked at the middle of its travel (reads %0.2f deg in the current frame).", hip.curPosDeg( true ) );
    DOG_LOG( "Measure the REAL thigh angle q1 there and put it into HipZeroCalibParams::q1_at_mid_deg," );
    DOG_LOG( "put SPAN %0.2f into expected_span_deg, and run again.", span_deg );
    DOG_LOG( "=============================================================" );

    return parked;
  }

  // ------------------------------- 7. Apply: the measured mid must read q1_at_mid_deg.
  const Real zero_shift_deg = mid_deg - params.q1_at_mid_deg;

  if ( params.max_zero_shift_deg > 0.0f && fabsf( zero_shift_deg ) > params.max_zero_shift_deg )
  {
    DOG_LOG_ERR( "calibrateHipZero: ZERO SHIFT %+0.2f deg exceeds the allowed %0.2f deg", zero_shift_deg, params.max_zero_shift_deg );
    return abortCalib( "calibrateHipZero", hip, knee, params.release_motors_on_abort, "new hip zero is implausibly far from the old one" );
  }

  const Real addon_before = hip.angleAddonDeg();
  hip.shiftZeroDeg( zero_shift_deg );

  DOG_LOG( "calibrateHipZero: ZERO SHIFT %+0.3f deg   angle_addon_deg  %0.3f -> %0.3f  <-- put THIS into RobotDogSetup::motor1_angle_addon_deg", zero_shift_deg, addon_before, hip.angleAddonDeg() );

  // Every hip reading just dropped by zero_shift_deg, so the frozen q2 = a2 - q1 must be recomputed in the NEW frame before the knee follower is used again.
  const Real q2_hold_new_deg = knee.curPosDeg( true ) - hip.curPosDeg( true );

  const Real lo_deg = min_stop_deg - zero_shift_deg + params.margin_deg;
  const Real hi_deg = max_stop_deg - zero_shift_deg - params.margin_deg;
  lim1 = phys::JointLimits( lo_deg, hi_deg );

  DOG_LOG( "calibrateHipZero: hip limits -> [%0.2f .. %0.2f] deg", lo_deg, hi_deg );

  // ------------------------------- 8. Park at the MIDDLE of the travel, not at zero:
  //     zero may legitimately sit close to a stop, and nothing has confirmed it yet.
  const bool parked = moveHipWithKneeFollow( hip, knee, params.q1_at_mid_deg, q2_hold_new_deg, 20.0f, cfg.run_current_A, 12000 );

  DOG_LOG( "calibrateHipZero: %s   hip %0.2f deg   knee a2 %0.2f deg", parked ? "OK" : "done, but the final move TIMED OUT", hip.curPosDeg( true ), knee.curPosDeg( true ) );
  DOG_LOG( "calibrateHipZero: the SHIN zero has just moved with the hip - re-run calibrateShinZero() now." );

  return parked;
}

