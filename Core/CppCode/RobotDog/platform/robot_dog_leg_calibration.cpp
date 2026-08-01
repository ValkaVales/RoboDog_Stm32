#include "../robot_dog_leg.h"
#include <zygo/math/common/scalar.h>
#include <cmath>

// ----------------------------------------------------------------- Auto-calibration of joint limits

// Gently moves one joint to both stops and returns the limits with some reserve.
// Moves ONLY the assigned motor, one joint at a time.
static bool calibrateOneJoint(
    Gim6010& motor,
    HomingConfig const& cfg,
    Real margin_deg,
    phys::JointLimits& out_lim )
{
  float min_stop_deg = 0.0f;
  float max_stop_deg = 0.0f;

  // dir = -1 -> toward the SMALLER joint angle;
  // dir = +1 -> toward the LARGER one.
  // (setVelocityDeg takes the velocity in the joint space and takes is_inverted into account, so the sign of 'dir' always matches the sign of the joint angle.)
  if ( !motor.findJointStopDeg( cfg, -1.0f, min_stop_deg ) )
    return false;

  if ( !motor.findJointStopDeg( cfg, +1.0f, max_stop_deg ) )
    return false;

  // the stoppers must be ordered and provide a working range
  Real lo = min2( min_stop_deg, max_stop_deg );
  Real hi = (min_stop_deg > max_stop_deg) ? min_stop_deg : max_stop_deg;

  lo += margin_deg;
  hi -= margin_deg;

  if ( !isGreater( hi, lo ) )
  {
    DOG_LOG_ERR( "calibrateOneJoint: degenerate range  stops [%0.2f .. %0.2f]  margin %0.2f", min_stop_deg, max_stop_deg, margin_deg );
    return false;
  }

  out_lim = phys::JointLimits( lo, hi );
  DOG_LOG( "joint range:  stops [%0.2f .. %0.2f]  ->  limits [%0.2f .. %0.2f] deg", min_stop_deg, max_stop_deg, lo, hi );
  return true;
}

bool RobotDog_Leg::calibrateJointLimits( Real margin_deg )
{
  DOG_LOG( "RobotDog_Leg::calibrateJointLimits()  margin %0.2f deg", margin_deg );

  Gim6010& motor0 = actuators.abduction();
  Gim6010& motor1 = actuators.hip();
  Gim6010& motor2 = actuators.knee();

  // Basic soft profile: low current + slow speed to ensure delicate contact with the stop.
  // push_current_A / max_travel_deg are tuned to the joint.
  HomingConfig cfg0;                                    // motor0 - abduction
  cfg0.detect                   = HomingDetect::BOTH;
  cfg0.homing_velocity_deg_s    =  12.0f;
  cfg0.push_current_A           =   2.5f;
  cfg0.stall_current_A          =   2.0f;                // ~75-80% от push_current_A
  cfg0.run_current_A            =  10.0f;
  cfg0.run_velocity_limit_deg_s = actuators.abductionConfig().max_velocity_deg_s;
  cfg0.stall_velocity_deg_s     =   3.0f;
  cfg0.min_travel_deg           =   5.0f;
  cfg0.max_travel_deg           = 280.0f;

  HomingConfig cfg1 = cfg0;                             // motor1 - hip
  cfg1.run_velocity_limit_deg_s = actuators.hipConfig().max_velocity_deg_s;
  cfg1.push_current_A           =   1.5f;
  cfg1.stall_current_A          =   1.0f;                // ~75-80% от push_current_A
  cfg1.max_travel_deg           = 320.0f;

  HomingConfig cfg2 = cfg0;                             // motor2 - knee
  cfg2.run_velocity_limit_deg_s = actuators.kneeConfig().max_velocity_deg_s;
  cfg2.push_current_A           =   1.2f;
  cfg2.stall_current_A          =   0.8f;                // ~75-80% от push_current_A
  cfg2.max_travel_deg           = 320.0f;

  phys::JointLimits new_lim0 = lim0;
  phys::JointLimits new_lim1 = lim1;
  phys::JointLimits new_lim2 = lim2;

  bool ok = true;
  ok = calibrateOneJoint( motor0, cfg0, margin_deg, new_lim0 ) && ok;
  ok = calibrateOneJoint( motor1, cfg1, margin_deg, new_lim1 ) && ok;
  ok = calibrateOneJoint( motor2, cfg2, margin_deg, new_lim2 ) && ok;

  if ( !ok )
  {
    DOG_LOG_ERR( "calibrateJointLimits: at least one joint FAILED; limits unchanged" );
    return false;
  }

  // apply atomically - only if all three joints have passed
  lim0 = new_lim0;
  lim1 = new_lim1;
  lim2 = new_lim2;

  // park each joint in the middle of the new range on positional control
  motor0.setModePosition();
  motor1.setModePosition();
  motor2.setModePosition();

  motor0.setAngleDeg( RAD2DEG( 0.5f * (lim0.min_angle_rad + lim0.max_angle_rad) ) );
  motor1.setAngleDeg( RAD2DEG( 0.5f * (lim1.min_angle_rad + lim1.max_angle_rad) ) );
  motor2.setAngleDeg( RAD2DEG( 0.5f * (lim2.min_angle_rad + lim2.max_angle_rad) ) );

  DOG_LOG( "calibrateJointLimits: OK" );
  return true;
}

// robot_dog_leg_calibration.cpp


// ----------------------------------------------------------- Soft Calibration of the Shin Zero: calibrateShinZero()

// Moves the joint by pre_release_deg OPPOSITE the search direction so that the procedure
// will work even if the launch is exactly at point-blank range (otherwise min_travel_deg will not be reached).
static bool releaseFromStop(
    Gim6010& motor,
    Real dir,
    Real pre_release_deg,
    Real velocity_deg_s,
    Real current_A
    )
{
  if ( !motor.setLimitsDeg( velocity_deg_s, current_A )
    || !motor.setModePosition()
    )
  {
    return false;
  }

  const Real cur_deg = motor.curPosDeg( true );
  if ( !std::isfinite( cur_deg ) )
    return false;

  const Real target_deg = cur_deg - dir * pre_release_deg;

  DOG_LOG( "releaseFromStop( motor %d  dir %0.2f  pre_release_deg %0.2f  velocity_deg_s %0.2f  current_A %0.2f )   cur_deg %0.2f  target_deg %0.2f",
      motor.motorId(), dir, pre_release_deg, velocity_deg_s, current_A, cur_deg, target_deg );

  if ( !motor.setAngleDeg( target_deg ) )
    return false;

  return motor.waitForTargetAngle( 2.0f, 5.0f, 5000 );
}

// Probes one stop TWICE. Real metal repeats; debris does not.
// release_before_first = false when the caller knows we are parked at the OPPOSITE stop.
static bool probeStopTwice(
    Gim6010& knee,
    HomingConfig const& cfg,
    Real dir,
    Real pre_release_deg,
    Real repeat_tol_deg,
    bool release_before_first,
    Real& out_a2_deg )
{
  Real probe[2] = { 0.0f, 0.0f };

  for ( int i = 0; i < 2; ++i )
  {
    if ( i > 0 || release_before_first )
    {
      if ( !releaseFromStop( knee, dir, pre_release_deg, cfg.post_home_velocity_limit_deg_s, cfg.push_current_A ) )
      {
        DOG_LOG_ERR( "probeStopTwice: could not release from stop" );
        return false;
      }
    }

    float stop_deg = 0.0f;
    if ( !knee.findJointStopDeg( cfg, dir, stop_deg ) )
    {
      DOG_LOG_ERR( "probeStopTwice: dir %+0.0f  probe %d: stop NOT found", dir, i + 1 );
      return false;
    }

    probe[i] = stop_deg;
  }

  const Real spread_deg = fabsf( probe[1] - probe[0] );
  out_a2_deg = 0.5f * ( probe[0] + probe[1] );

  DOG_LOG( "probeStopTwice: dir %+0.0f  probes [%0.2f  %0.2f] deg  spread %0.2f deg", dir, probe[0], probe[1], spread_deg );

  if ( spread_deg > repeat_tol_deg )
  {
    DOG_LOG_ERR( "probeStopTwice: dir %+0.0f  NOT repeatable (spread %0.2f > %0.2f deg) - compliant obstacle, not a hard stop", dir, spread_deg, repeat_tol_deg );
    return false;
  }

  return true;
}

// Single exit on abort: the zero is NOT touched, the leg is left in a state a human can fix.
static bool abortShinZero( Gim6010& hip, Gim6010& knee, bool release_motors, char const* reason )
{
  DOG_LOG_ERR( "=============================================================" );
  DOG_LOG_ERR( "calibrateShinZero: ABORTED -- %s", reason );
  DOG_LOG_ERR( "Zero NOT changed, limits NOT changed." );
  DOG_LOG_ERR( "Clear whatever is around the shin, put the leg into a sane pose by hand, then run the calibration again." );
  DOG_LOG_ERR( "=============================================================" );

  if ( release_motors )
  {
    knee.requestStateIdle();   // goes limp - the robot must be on a stand
    hip .requestStateIdle();
  } else
  {
    const Real knee_deg = knee.curPosDeg( true );
    const Real hip_deg  = hip .curPosDeg( true );

    knee.setLimitsDeg( 40.0f, 3.0f );  knee.setModePosition();  knee.setAngleDeg( knee_deg );
    hip .setLimitsDeg( 40.0f, 3.0f );  hip .setModePosition();  hip .setAngleDeg( hip_deg  );
  }

  return false;
}


bool RobotDog_Leg::setMaxLimits( float run_current_A )
{
  Gim6010& abduction = actuators.abduction();
  Gim6010& hip       = actuators.hip();
  Gim6010& knee      = actuators.knee();

  bool ok = true;
  if ( !abduction.setLimitsDeg(actuators.abductionConfig().max_velocity_deg_s, run_current_A ) ) ok = false;
  if ( !hip      .setLimitsDeg(actuators.hipConfig      ().max_velocity_deg_s, run_current_A ) ) ok = false;
  if ( !knee     .setLimitsDeg(actuators.kneeConfig     ().max_velocity_deg_s, run_current_A ) ) ok = false;
  return ok;
}

bool RobotDog_Leg::calibrateShinZero( ShinZeroCalibParams const& params )
{
  DOG_LOG( "RobotDog_Leg::calibrateShinZero()  expected span %0.2f +-%0.2f deg", params.expected_span_deg, params.span_tolerance_deg );

  if ( !actuators.isEnabled() )
  {
    DOG_LOG_ERR( "calibrateShinZero: leg has no hardware" );
    return false;
  }

  Gim6010& hip  = actuators.hip();
  Gim6010& knee = actuators.knee();

  if ( !std::isfinite( params.expected_span_deg   )
    || !std::isfinite( params.span_tolerance_deg  ) || params.span_tolerance_deg  < 0.0f
    || !std::isfinite( params.stop_repeat_tol_deg ) || params.stop_repeat_tol_deg < 0.0f
    || !std::isfinite( params.max_zero_shift_deg  )
    || !std::isfinite( params.max_hip_drift_deg   ) || params.max_hip_drift_deg   < 0.0f
    || !std::isfinite( params.margin_deg          ) || params.margin_deg          < 0.0f
    || (params.expected_span_deg > 0.0f && params.expected_span_deg >= 360.0f) )
  {
    DOG_LOG_ERR( "calibrateShinZero: bad params" );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "invalid calibration parameters" );
  }

  if ( !hip.checkIsAlive() || !knee.checkIsAlive() )
    return abortShinZero( hip, knee, false, "hip or knee is offline / in fault" );

  // ------------------------------- 1. The hip rigidly holds its current position.
  const Real hip_hold_deg = hip.curPosDeg( true );

  if ( !std::isfinite( hip_hold_deg ) )
  {
    DOG_LOG_ERR( "calibrateShinZero: bad hip_hold_deg" );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "hip could not hold its starting angle" );
  }
  
  if ( !hip.setLimitsDeg( 60.0f, 10.0f )
    || !hip.setModePosition()
    || !hip.setAngleDeg( hip_hold_deg )
    || !hip.waitForTargetAngle( 1.0f, 5.0f, 4000 )
    )
  {
    return abortShinZero( hip, knee, params.release_motors_on_abort, "hip could not hold its starting angle" );
  }

  DOG_LOG( "calibrateShinZero: hip held at %0.2f deg", hip_hold_deg );

  // ------------------------------- 2. Soft search profile.
  HomingConfig cfg;
  cfg.detect                          = HomingDetect::BOTH;
  cfg.homing_velocity_deg_s           =  32.0f;
  cfg.push_current_A                  =   1.2f;
  cfg.stall_current_A                 =   0.8f;
  cfg.run_current_A                   =  10.0f;
  cfg.run_velocity_limit_deg_s        =  60.0f;
  cfg.post_home_velocity_limit_deg_s  =  40.0f;
  cfg.stall_velocity_deg_s            =   3.0f;
  cfg.stall_dwell_ms                  = 250;
  cfg.min_travel_deg                  =   5.0f;
  cfg.max_travel_deg                  = 340.0f;

  const Real PRE_RELEASE_DEG = 8.0f;

  // ------------------------------- 3. Both stops, each probed twice.
  Real a2_min_deg = 0.0f;
  if ( !probeStopTwice( knee, cfg, -1.0f, PRE_RELEASE_DEG, params.stop_repeat_tol_deg, true, a2_min_deg ) )
    return abortShinZero( hip, knee, params.release_motors_on_abort, "LOWER stop is missing or not repeatable" );

  const Real hip_at_min_deg = hip.curPosDeg( true );

  // We are parked at the LOWER stop -- no pre-release before the first upper probe, it would only push us deeper into the stop we are standing in.
  Real a2_max_deg = 0.0f;
  if ( !probeStopTwice( knee, cfg, +1.0f, PRE_RELEASE_DEG, params.stop_repeat_tol_deg, false, a2_max_deg ) )
    return abortShinZero( hip, knee, params.release_motors_on_abort, "UPPER stop is missing or not repeatable" );

  const Real hip_at_max_deg = hip.curPosDeg( true );

  // ------------------------------- 4. The hip must not have moved.
  const Real hip_drift_deg = max2( fabsf( hip_at_min_deg - hip_hold_deg ),
                                   fabsf( hip_at_max_deg - hip_hold_deg ) );

  if ( hip_drift_deg > params.max_hip_drift_deg )
  {
    DOG_LOG_ERR( "calibrateShinZero: hip drifted %0.2f deg (limit %0.2f)  [%0.2f / %0.2f], was %0.2f", hip_drift_deg, params.max_hip_drift_deg, hip_at_min_deg, hip_at_max_deg, hip_hold_deg );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "hip did not hold still" );
  }

  // ------------------------------- 5. Drive angles -> relative knee angle: q2 = a2 - q1
  const Real q2_min_deg = a2_min_deg - hip_at_min_deg;
  const Real q2_max_deg = a2_max_deg - hip_at_max_deg;
  const Real span_deg   = q2_max_deg - q2_min_deg;

  DOG_LOG( "calibrateShinZero: stops a2 [%0.2f .. %0.2f] deg   hip at stops [%0.2f / %0.2f] deg", a2_min_deg, a2_max_deg, hip_at_min_deg, hip_at_max_deg );
  DOG_LOG( "calibrateShinZero: knee q2 [%0.2f .. %0.2f] deg   SPAN %0.2f deg", q2_min_deg, q2_max_deg, span_deg );

  // ------------------------------- 6. Main guard: the span must match the mechanics.
  if ( params.expected_span_deg > 0.0f )
  {
    const Real span_error_deg = span_deg - params.expected_span_deg;

    if ( fabsf( span_error_deg ) > params.span_tolerance_deg )
    {
      DOG_LOG_ERR( "calibrateShinZero: SPAN MISMATCH  measured %0.2f, expected %0.2f +-%0.2f (off by %+0.2f deg)", span_deg, params.expected_span_deg, params.span_tolerance_deg, span_error_deg );

      DOG_LOG_ERR( span_error_deg < 0.0f
        ? "  travel is SHORTER than it should be - something is blocking the shin"
        : "  travel is LONGER than it should be - a stop was missed, or the belt slipped" );

      return abortShinZero( hip, knee, params.release_motors_on_abort, "measured span does not match the mechanics" );
    }
  } else
  {
    DOG_LOG_ERR( "calibrateShinZero: span check DISABLED. Measured %0.2f deg - put this into ShinZeroCalibParams::expected_span_deg and never run without the check again.", span_deg );
  }

  if ( !std::isfinite( span_deg )
    || span_deg <= 0.0f
    || span_deg >= 360.0f
    )
  {
    DOG_LOG_ERR( "calibrateShinZero: bad span_deg  %0.2f", span_deg );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "span must be finite and inside (0, 360) deg" );
  }

  if ( 2.0f * params.margin_deg >= span_deg )
  {
    DOG_LOG_ERR( "calibrateShinZero:  2.0f * params.margin_deg >= span_deg   (2.0f * %0.2f >= %0.2f)", params.margin_deg, span_deg );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "margin removes the whole measured knee range" );
  }

  // ------------------------------- 7. Second guard: the zero itself must not jump.
  const Real q2_mid_deg   = 0.5f * ( q2_min_deg + q2_max_deg );
  const Real addon_before = knee.angleAddonDeg();
  const Real addon_after  = addon_before + q2_mid_deg;   // the knee is not inverted

  if ( params.max_zero_shift_deg > 0.0f && fabsf( q2_mid_deg ) > params.max_zero_shift_deg )
  {
    DOG_LOG_ERR( "calibrateShinZero: ZERO SHIFT %+0.2f deg exceeds the allowed %0.2f deg - span is right but BOTH stops moved together", q2_mid_deg, params.max_zero_shift_deg );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "new zero is implausibly far from the old one" );
  }

  // ------------------------------- 8. Everything checks out: apply.
  DOG_LOG( "calibrateShinZero: ZERO SHIFT %+0.3f deg   angle_addon_deg  %0.3f -> %0.3f  <-- put THIS into RobotDogSetup::motor2_angle_addon_deg", q2_mid_deg, addon_before, addon_after );

  knee.shiftZeroDeg( q2_mid_deg );

  const Real half_deg = 0.5f * span_deg - params.margin_deg;
  lim2 = phys::JointLimits( -half_deg, half_deg );
  DOG_LOG( "calibrateShinZero: knee limits -> [%0.2f .. %0.2f] deg", -half_deg, half_deg );

  // ------------------------------- 9. Park at q1 = 0, q2 = 0.
  if ( !hip .setLimitsDeg( 60.0f, cfg.run_current_A )
    || !knee.setLimitsDeg( 60.0f, cfg.run_current_A )
    )
  {
    DOG_LOG_ERR( "calibrateShinZero: setLimitsDeg FAILED" );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "could not configure final positioning" );
  }
    
  if ( !hip .setModePosition()
    || !knee.setModePosition()
    )
  {
    DOG_LOG_ERR( "calibrateShinZero: setModePosition FAILED" );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "could not configure final positioning" );
  }

  // 9a. Knee to the fresh zero with the hip still: a2 = q1  =>  q2 = 0. Middle of travel.
  const Real hip_now_deg = hip.curPosDeg( true );
  if ( !std::isfinite( hip_now_deg ) )
  {
    DOG_LOG_ERR( "calibrateShinZero: bad hip_now_deg" );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "knee could not reach the fresh zero" );
  }
  
  if ( !knee.setAngleDeg( hip_now_deg ) )
  {
    DOG_LOG_ERR( "calibrateShinZero: setAngleDeg FAILED" );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "knee could not reach the fresh zero" );
  }
  
  if ( !knee.waitForTargetAngle( 1.0f, 5.0f, 12000 ) )
  {
    DOG_LOG_ERR( "calibrateShinZero: waitForTargetAngle FAILED" );
    return abortShinZero( hip, knee, params.release_motors_on_abort, "knee could not reach the fresh zero" );
  }

  // 9b. Then both motors to the same angle: while a1 == a2, q2 = a2 - a1 stays
  //     identically zero and the shin cannot reach its stop on the way.
  const Real RAMP_RATE_DEG_S = 20.0f;
  const u32  RAMP_STEP_MS    = 25;
  const Real step_deg        = RAMP_RATE_DEG_S * 0.001f * Real(RAMP_STEP_MS);
  const int  steps           = 1 + (int)( fabsf( hip_now_deg ) / step_deg );

  for ( int i = 1; i <= steps; ++i )
  {
    const Real a = hip_now_deg * ( Real(steps - i) / Real(steps) );
    if ( !hip .setAngleDeg( a )
      || !knee.setAngleDeg( a ) )
    {
      return abortShinZero( hip, knee, params.release_motors_on_abort, "CAN command failed during final ramp" );
    }

    dogDelayMs( RAMP_STEP_MS );
  }

  if ( !hip .setAngleDeg( 0.0f )
    || !knee.setAngleDeg( 0.0f ) )
  {
    return abortShinZero( hip, knee, params.release_motors_on_abort, "could not command final zero" );
  }

  bool ok = true;
  if ( !hip .waitForTargetAngle( 1.0f, 5.0f, 6000 ) ) ok = false;
  if ( !knee.waitForTargetAngle( 1.0f, 5.0f, 6000 ) ) ok = false;

  // ----------------------------------------- 10. Returning max limits
  if ( !setMaxLimits( cfg.run_current_A ) )
    ok = false;

  DOG_LOG( "calibrateShinZero: %s   hip %0.2f deg   knee a2 %0.2f deg",
           ok ? "OK" : "done, but the final move TIMED OUT",
           hip .curPosDeg( true ),
           knee.curPosDeg( true ) );

  return ok;
}

