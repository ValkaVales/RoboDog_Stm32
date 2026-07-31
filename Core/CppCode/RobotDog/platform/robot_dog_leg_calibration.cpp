#include "../robot_dog_leg.h"
#include <zygo/math/common/scalar.h>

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


// ----------------------------------------------------------- Soft Calibration of the Shin Zero

// Moves the joint by pre_release_deg OPPOSITE the search direction so that the procedure
// will work even if the launch is exactly at point-blank range (otherwise min_travel_deg will not be reached).
static void releaseFromStop(
    Gim6010& motor,
    Real dir,
    Real pre_release_deg,
    Real velocity_deg_s,
    Real current_A
    )
{
  motor.setLimitsDeg( velocity_deg_s, current_A );
  motor.setModePosition();

  const Real cur_deg = motor.curPosDeg( true );
  const Real target_deg = cur_deg - dir * pre_release_deg;

  DOG_LOG( "releaseFromStop( motor %d  dir %0.2f  pre_release_deg %0.2f  velocity_deg_s %0.2f  current_A %0.2f )   cur_deg %0.2f  target_deg %0.2f",
      motor.motorId(), dir, pre_release_deg, velocity_deg_s, current_A, cur_deg, target_deg );

  motor.setAngleDeg( target_deg );
  motor.waitForTargetAngle( 2.0f, 5.0f, 5000 ); // best effort, the result is not critical
}


bool RobotDog_Leg::calibrateShinZero( Real margin_deg )
{
  DOG_LOG( "RobotDog_Leg::calibrateShinZero()  margin %0.2f deg", margin_deg );

  if ( !actuators.isEnabled() )
  {
    DOG_LOG_ERR( "calibrateShinZero: leg has no hardware" );
    return false;
  }

  Gim6010& hip  = actuators.hip();
  Gim6010& knee = actuators.knee();

  if ( !hip.checkIsAlive() || !knee.checkIsAlive() )
  {
    DOG_LOG_ERR( "calibrateShinZero: hip or knee is offline / in fault" );
    return false;
  }

  // ----------------------------------------- 1. The thigh rigidly holds its current position.
  // Without this, the a2 -> q2 conversion is meaningless: the tibia drive angle a2 = q1 + q2, and any movement of the thigh under its own weight will go directly into the stop dimension.
  const Real hip_hold_deg = hip.curPosDeg( true );

  hip.setLimitsDeg( 60.0f, 10.0f );
  hip.setModePosition();
  hip.setAngleDeg( hip_hold_deg );
  hip.waitForTargetAngle( 1.0f, 5.0f, 4000 );

  DOG_LOG( "calibrateShinZero: hip held at %0.2f deg", hip_hold_deg );

  // ----------------------------------------- 2. Soft search profile.
  // run_velocity_limit is intentionally NOT the combat 1500 deg/s: findJointStopDeg() restores this value after each stop, and everything should remain slow for the entire procedure.
  HomingConfig cfg;
  cfg.detect                          = HomingDetect::BOTH;
  cfg.homing_velocity_deg_s           =  12.0f;
  cfg.push_current_A                  =   1.2f;
  cfg.stall_current_A                 =   0.8f;  // ~70% from push_current_A
  cfg.run_current_A                   =  10.0f;
  cfg.run_velocity_limit_deg_s        =  60.0f;
  cfg.post_home_velocity_limit_deg_s  =  40.0f;
  cfg.stall_velocity_deg_s            =   3.0f;
  cfg.stall_dwell_ms                  = 250;
  cfg.min_travel_deg                  =   5.0f;
  cfg.max_travel_deg                  = 340.0f;  // obviously less than the output shaft speed

  const Real PRE_RELEASE_DEG = 8.0f;

  // ----------------------------------------- 3. Stopper "to the left" (towards the smaller angle)
  releaseFromStop( knee, -1.0f, PRE_RELEASE_DEG, cfg.post_home_velocity_limit_deg_s, cfg.push_current_A );

  float a2_min_deg = 0.0f;
  if ( !knee.findJointStopDeg( cfg, -1.0f, a2_min_deg ) )
  {
    DOG_LOG_ERR( "calibrateShinZero: LOWER stop NOT found" );
    return false;
  }

  const Real hip_at_min_deg = hip.curPosDeg( true );

  // ----------------------------------------- 4. Stopper "on the right"
  releaseFromStop( knee, +1.0f, PRE_RELEASE_DEG, cfg.post_home_velocity_limit_deg_s, cfg.push_current_A );

  float a2_max_deg = 0.0f;
  if ( !knee.findJointStopDeg( cfg, +1.0f, a2_max_deg ) )
  {
    DOG_LOG_ERR( "calibrateShinZero: UPPER stop NOT found" );
    return false;
  }

  const Real hip_at_max_deg = hip.curPosDeg( true );

  // ----------------------------------------- 5. From the DRIVE angles of the shin to the relative knee angle: q2 = a2 - q1
  const Real q2_min_deg = a2_min_deg - hip_at_min_deg;
  const Real q2_max_deg = a2_max_deg - hip_at_max_deg;
  const Real span_deg   = q2_max_deg - q2_min_deg;

  const Real hip_drift_deg = max2( fabsf( hip_at_min_deg - hip_hold_deg ),
                                   fabsf( hip_at_max_deg - hip_hold_deg ) );

  if ( hip_drift_deg > 2.0f )
    DOG_LOG_ERR( "calibrateShinZero: hip drifted %0.2f deg during the search -- zero is that imprecise", hip_drift_deg );

  if ( !isGreater( span_deg, 2.0f * margin_deg + 5.0f ) )
  {
    DOG_LOG_ERR( "calibrateShinZero: degenerate span %0.2f deg -- stops NOT trusted", span_deg );
    return false;
  }

  if ( span_deg >= 360.0f )
  {
    DOG_LOG_ERR( "calibrateShinZero: span %0.2f deg >= 360 -- a single-turn encoder can NOT resolve this zero", span_deg );
    return false;
  }

  // ----------------------------------------- 6. The middle of the stops is the new zero of the shin
  const Real q2_mid_deg   = 0.5f * (q2_min_deg + q2_max_deg);
  const Real addon_before = knee.angleAddonDeg();
  const Real addon_after  = addon_before + q2_mid_deg; // колено не инвертировано

  DOG_LOG( "calibrateShinZero: stops a2 [%0.2f .. %0.2f] deg   hip at stops [%0.2f / %0.2f] deg", a2_min_deg, a2_max_deg, hip_at_min_deg, hip_at_max_deg );
  DOG_LOG( "calibrateShinZero: knee q2 [%0.2f .. %0.2f] deg   span %0.2f deg   MIDDLE = %0.2f deg", q2_min_deg, q2_max_deg, span_deg, q2_mid_deg );
  DOG_LOG( "calibrateShinZero: ZERO SHIFT %+0.3f deg   angle_addon_deg  %0.3f -> %0.3f   <-- put THIS into RobotDogSetup::motor2_angle_addon_deg", q2_mid_deg, addon_before, addon_after );

  knee.shiftZeroDeg( q2_mid_deg );

  // ----------------------------------------- 7. Knee limits are now symmetrical about the fresh zero
  const Real half_deg = 0.5f * span_deg - margin_deg;
  lim2 = phys::JointLimits( -half_deg, half_deg );
  DOG_LOG( "calibrateShinZero: knee limits -> [%0.2f .. %0.2f] deg", -half_deg, half_deg );

  // ----------------------------------------- 8. Уходим в q1 = 0, q2 = 0.
  hip .setLimitsDeg( 60.0f, cfg.run_current_A );
  knee.setLimitsDeg( 60.0f, cfg.run_current_A );
  hip .setModePosition();
  knee.setModePosition();

  // 8a. First, lower the shin to a new zero with the hip still: a2 = q1 => q2 = 0.
  // This is the midpoint of the stroke, the safest possible point.
  const Real hip_now_deg = hip.curPosDeg( true );
  knee.setAngleDeg( hip_now_deg );
  knee.waitForTargetAngle( 1.0f, 5.0f, 12000 );

  // 8b. Then we move BOTH motors to the same angle.
  // While a1 == a2, the relative knee angle q2 = a2 - a1 is identically equal to zero,
  // and the shin physically cannot hit its stop along the road.
  const Real RAMP_RATE_DEG_S = 20.0f;
  const u32  RAMP_STEP_MS    = 25;
  const Real step_deg        = RAMP_RATE_DEG_S * 0.001f * Real(RAMP_STEP_MS);
  const int  steps           = 1 + (int)( fabsf( hip_now_deg ) / step_deg );

  for ( int i = 1; i <= steps; ++i )
  {
    const Real a = hip_now_deg * ( Real(steps - i) / Real(steps) );
    hip .setAngleDeg( a );
    knee.setAngleDeg( a );
    dogDelayMs( RAMP_STEP_MS );
  }

  hip .setAngleDeg( 0.0f );
  knee.setAngleDeg( 0.0f );

  bool ok = true;
  if ( !hip .waitForTargetAngle( 1.0f, 5.0f, 6000 ) ) ok = false;
  if ( !knee.waitForTargetAngle( 1.0f, 5.0f, 6000 ) ) ok = false;

  // ----------------------------------------- 9. Returning basic limits
  hip .setLimitsDeg( actuators.hipConfig ().max_velocity_deg_s, cfg.run_current_A );
  knee.setLimitsDeg( actuators.kneeConfig().max_velocity_deg_s, cfg.run_current_A );

  DOG_LOG( "calibrateShinZero: %s   hip %0.2f deg   knee a2 %0.2f deg",
           ok ? "OK" : "done, but the final move TIMED OUT",
           hip .curPosDeg( true ),
           knee.curPosDeg( true ) );

  return ok;
}

