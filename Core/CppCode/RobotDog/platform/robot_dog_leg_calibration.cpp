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
