#include "robot_dog_leg.h"
//#include "MotorState/motor_state.h"
#include <Dbg/dbg.h>
#include <MyMath/Common/base.h>
#include "motors_consts.h"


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
  HardStopProbeConfig cfg;
  cfg.detect = HomingDetect::BOTH;

  // These are deliberately slow/weak starting values. Increase current only
  // enough for the unloaded and supported link to move reliably.
  cfg.search_velocity_deg_s = 5.0f;
  cfg.search_current_A       = 0.5f;
  cfg.stall_velocity_deg_s   = 1.0f;
  cfg.stall_current_A        = 0.35f;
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

