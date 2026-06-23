#include "robot_dog_leg.h"
//#include "MotorState/motor_state.h"
#include <Common/common.h>
#include <Dbg/dbg.h>
#include <MyMath/Common/base.h>
#include "motors_consts.h"

/*
bool RobotDog_Leg::detectOneJointLimits(
  Gim6010& motor,
  char const* joint_name,
  float normal_velocity_limit_deg_s,
  float normal_current_A,
  float max_search_travel_deg,
  float software_margin_deg,
  JointLimits& out_limits
)
{
  logg( "RobotDog_Leg::detectOneJointLimits" );

  HardStopProbeConfig cfg;
  cfg.detect = HomingDetect::BOTH;

  // These are deliberately slow/weak starting values. Increase current only
  // enough for the unloaded and supported link to move reliably.
  cfg.search_velocity_deg_s  = 5.0f;
  cfg.search_current_A       = 5.0f;
  cfg.stall_velocity_deg_s   = 1.0f;
  cfg.stall_current_A        = 4.0f; // 80% from search_current_A
  cfg.stall_dwell_ms         = 250;

  cfg.pre_release_deg        = 2.0f;
  cfg.release_after_stop_deg = 5.0f;
  cfg.release_velocity_deg_s = 5.0f;
  cfg.release_current_A      = 0.5f;

  cfg.normal_velocity_limit_deg_s = normal_velocity_limit_deg_s;
  cfg.normal_current_A             = normal_current_A;
  cfg.max_search_travel_deg        = max_search_travel_deg;
  cfg.timeout_ms                   = 60000;

  HardStopProbeResult min_stop;
  cfg.direction = -1.0f;

  logg( "Detecting %s lower hard stop", joint_name );
  if ( !motor.probeHardStop(cfg, min_stop) )
  {
    logErr( "Failed to detect %s lower hard stop", joint_name );
    return false;
  }

  HardStopProbeResult max_stop;
  cfg.direction = +1.0f;

  logg( "Detecting %s upper hard stop", joint_name );
  if ( !motor.probeHardStop(cfg, max_stop) )
  {
    logErr( "Failed to detect %s upper hard stop", joint_name );
    return false;
  }

  const float hard_min_deg = min_stop.stop_joint_angle_deg;
  const float hard_max_deg = max_stop.stop_joint_angle_deg;
  const float hard_span_deg = hard_max_deg - hard_min_deg;

  if ( hard_span_deg <= 2.0f * software_margin_deg + 5.0f )
  {
    logErr(
      "%s: invalid hard-stop range: min %0.2f max %0.2f span %0.2f deg",
      joint_name,
      hard_min_deg,
      hard_max_deg,
      hard_span_deg
    );
    return false;
  }

  const float soft_min_deg = hard_min_deg + software_margin_deg;
  const float soft_max_deg = hard_max_deg - software_margin_deg;

  // JointLimits currently supports only the conventional [-180, +180] range.
  if ( soft_min_deg < -180.0f || soft_max_deg > 180.0f )
  {
    logErr(
      "%s: detected range [%0.2f, %0.2f] is outside JointLimits representation",
      joint_name,
      soft_min_deg,
      soft_max_deg
    );
    return false;
  }

  out_limits = JointLimits( soft_min_deg, soft_max_deg );

  logg(
    "%s limits: hard [%0.2f, %0.2f], soft [%0.2f, %0.2f] deg",
    joint_name,
    hard_min_deg,
    hard_max_deg,
    soft_min_deg,
    soft_max_deg
  );

  return true;
}


bool RobotDog_Leg::detectJointLimits()
{
  logg( "RobotDog_Leg::detectJointLimits()" );

  // Do not commit partially detected limits. The kinematics receives the new
  // range only after all three joints were measured successfully.
  JointLimits detected_lim0;
  JointLimits detected_lim1;
  JointLimits detected_lim2;

  const float SOFTWARE_MARGIN_DEG = 4.0f;
  const float NORMAL_CURRENT_A = 10.0f;

  if ( !detectOneJointLimits(
        motor0,
        "abduction",
        MOTOR0_MAX_VELOCITY_DEG_S,
        NORMAL_CURRENT_A,
        140.0f,
        SOFTWARE_MARGIN_DEG,
        detected_lim0
      ) )
    return false;

  if ( !detectOneJointLimits(
        motor1,
        "hip",
        MOTOR1_MAX_VELOCITY_DEG_S,
        NORMAL_CURRENT_A,
        240.0f,
        SOFTWARE_MARGIN_DEG,
        detected_lim1
      ) )
    return false;

  if ( !detectOneJointLimits(
        motor2,
        "knee",
        MOTOR2_MAX_VELOCITY_DEG_S,
        NORMAL_CURRENT_A,
        300.0f,
        SOFTWARE_MARGIN_DEG,
        detected_lim2
      ) )
    return false;

  lim0 = detected_lim0;
  lim1 = detected_lim1;
  lim2 = detected_lim2;

  leg_kinematics.setJointLimits( lim0, lim1, lim2 );

  // A second protection layer for direct motor.setAngleDeg()/setAngleRad() calls.
  motor0.setAngleLimitsDeg( lim0.minAngleDeg(), lim0.maxAngleDeg() );
  motor1.setAngleLimitsDeg( lim1.minAngleDeg(), lim1.maxAngleDeg() );
  motor2.setAngleLimitsDeg( lim2.minAngleDeg(), lim2.maxAngleDeg() );

  logg( "RobotDog_Leg::detectJointLimits(): all joint limits updated" );
  return true;
}
*/


// ----------------------------------------------------------------- Auto-calibration of joint limits

// Gently moves one joint to both stops and returns the limits with some reserve.
// Moves ONLY the assigned motor, one joint at a time.
static bool calibrateOneJoint(
    Gim6010& motor,
    HomingConfig const& cfg,
    float margin_deg,
    JointLimits& out_lim )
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
  float lo = min2( min_stop_deg, max_stop_deg );
  float hi = (min_stop_deg > max_stop_deg) ? min_stop_deg : max_stop_deg;

  lo += margin_deg;
  hi -= margin_deg;

  if ( !isGreater( hi, lo ) )
  {
    logErr( "calibrateOneJoint: degenerate range  stops [%0.2f .. %0.2f]  margin %0.2f", min_stop_deg, max_stop_deg, margin_deg );
    return false;
  }

  out_lim = JointLimits( lo, hi );
  logg( "joint range:  stops [%0.2f .. %0.2f]  ->  limits [%0.2f .. %0.2f] deg", min_stop_deg, max_stop_deg, lo, hi );
  return true;
}

bool RobotDog_Leg::calibrateJointLimits( float margin_deg )
{
  logg( "RobotDog_Leg::calibrateJointLimits()  margin %0.2f deg", margin_deg );

  // Basic soft profile: low current + slow speed to ensure delicate contact with the stop.
  // push_current_A / max_travel_deg are tuned to the joint.
  HomingConfig cfg0;                                    // motor0 - abduction
  cfg0.detect                   = HomingDetect::BOTH;
  cfg0.homing_velocity_deg_s    =  12.0f;
  cfg0.push_current_A           =   2.5f;
  cfg0.stall_current_A          =   2.0f;                // ~75-80% от push_current_A
  cfg0.run_current_A            =  10.0f;
  cfg0.run_velocity_limit_deg_s = MOTOR0_MAX_VELOCITY_DEG_S;
  cfg0.stall_velocity_deg_s     =   3.0f;
  cfg0.min_travel_deg           =   5.0f;
  cfg0.max_travel_deg           = 280.0f;

  HomingConfig cfg1 = cfg0;                             // motor1 - hip
  cfg1.run_velocity_limit_deg_s = MOTOR1_MAX_VELOCITY_DEG_S;
  cfg1.push_current_A           =   1.5f;
  cfg1.stall_current_A          =   1.0f;                // ~75-80% от push_current_A
  cfg1.max_travel_deg           = 320.0f;

  HomingConfig cfg2 = cfg0;                             // motor2 - knee
  cfg2.run_velocity_limit_deg_s = MOTOR2_MAX_VELOCITY_DEG_S;
  cfg2.push_current_A           =   1.2f;
  cfg2.stall_current_A          =   0.8f;                // ~75-80% от push_current_A
  cfg2.max_travel_deg           = 320.0f;

  JointLimits new_lim0 = lim0;
  JointLimits new_lim1 = lim1;
  JointLimits new_lim2 = lim2;

  bool ok = true;
  ok = calibrateOneJoint( motor0, cfg0, margin_deg, new_lim0 ) && ok;
  ok = calibrateOneJoint( motor1, cfg1, margin_deg, new_lim1 ) && ok;
  ok = calibrateOneJoint( motor2, cfg2, margin_deg, new_lim2 ) && ok;

  if ( !ok )
  {
    logErr( "calibrateJointLimits: at least one joint FAILED; limits unchanged" );
    return false;
  }

  // apply atomically - only if all three joints have passed
  lim0 = new_lim0;
  lim1 = new_lim1;
  lim2 = new_lim2;
  //leg_kinematics.setLimits( lim0, lim1, lim2 );

  // park each joint in the middle of the new range on positional control
  motor0.setModePosition();
  motor1.setModePosition();
  motor2.setModePosition();

  motor0.setAngleDeg( RAD2DEG( 0.5f * (lim0.min_angle_rad + lim0.max_angle_rad) ) );
  motor1.setAngleDeg( RAD2DEG( 0.5f * (lim1.min_angle_rad + lim1.max_angle_rad) ) );
  motor2.setAngleDeg( RAD2DEG( 0.5f * (lim2.min_angle_rad + lim2.max_angle_rad) ) );

  logg( "calibrateJointLimits: OK" );
  return true;
}


