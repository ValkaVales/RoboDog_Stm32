#include "robot_dog_leg.h"
#include <zygo/core/assert.h>
#include <cmath>


RobotDog_Leg::FreeJogParams::FreeJogParams()
  : report_threshold_deg   ( 3.0f )
  , min_report_interval_ms (  250 )
  , settle_ms              (  400 )
  , duration_ms            (    0 )   // forever
{
}

RobotDog_Leg::HipZeroCalibParams::HipZeroCalibParams()
  : q1_at_mid_deg       ( NAN )    // measuring run by default
  , expected_span_deg   ( 153.88f )   // measure it once, then hard-code it here
  , span_tolerance_deg  (  10.0f )
  , stop_repeat_tol_deg (   2.0f )
  , max_zero_shift_deg  (   0.0f )  // disabled until the first honest zero exists
  , max_knee_drift_deg  (   5.0f )
  , margin_deg          (   3.0f )
  , release_motors_on_abort ( true )
{
}

RobotDog_Leg::ShinZeroCalibParams::ShinZeroCalibParams()
  : expected_span_deg   ( 283.40f )
  , span_tolerance_deg  (  15.0f )
  , stop_repeat_tol_deg (   2.0f )
  , max_zero_shift_deg  (  30.0f )
  , max_hip_drift_deg   (   2.0f )
  , margin_deg          (   3.0f )   // indent from the stops for the new software limits
  , release_motors_on_abort ( true )
{
}


LegKinematicsConfig RobotDog_Leg::makeKinematicsConfig( RobotDogConfig const& config, KneeBend knee_bend )
{
  LegKinematicsConfig c = config.leg_kinematics;
  c.preferred_knee = knee_bend;
  return c;
}

RobotDog_Leg::RobotDog_Leg(
      char const* leg_name
    , Vector3             const& leg_origin_body_mm
    , LegActuators::Setup const& actuators_setup
    , RobotDogConfig      const& config
    , LegJointConfigs     const& joints
    , KneeBend knee_bend
  )
  : leg_name            ( leg_name )
  , leg_origin_body_mm  ( leg_origin_body_mm )

  , actuators ( actuators_setup, config, joints )

  , lim0 ( joints.abduction.min_angle_deg, joints.abduction.max_angle_deg )
  , lim1 ( joints.hip      .min_angle_deg, joints.hip      .max_angle_deg )
  , lim2 ( joints.knee     .min_angle_deg, joints.knee     .max_angle_deg )

  , leg_kinematics( makeKinematicsConfig( config, knee_bend ), lim0, lim1, lim2 )

  , prev_goal_point_idx ( -1 )
  , was_moved_to_first_goal_point ( false )
{
}

bool RobotDog_Leg::legacyInit()
{
  DOG_LOG( "RobotDog_Leg::legacyInit()" );

  if ( !actuators.legacyInit() )
  {
    DOG_LOG_ERR( "RobotDog_Leg::legacyInit(): actuators NOT armed! The leg stays disarmed" );
    return false;
  }

  initControllerData();
  return true;
}

void RobotDog_Leg::initControllerData()
{
  if ( goal_points.empty() )
    initGoalPoints();
}

bool RobotDog_Leg::readFootPosition( Vector3& out_local_pos_m )
{
  phys::JointAngles q;
  if ( !actuators.readJointAnglesRad( q ) )
    return false;

  out_local_pos_m = leg_kinematics.forward( q );
  return true;
}


bool RobotDog_Leg::setJointAnglesRad( phys::JointAngles const& q )
{
  // The backend owns actuator-space conversion; the shared leg owns the current logical joint limits.
  // This also keeps the check correct after calibrateJointLimits() changes lim0/lim1/lim2.
  ZgAssert( leg_kinematics.isInsideLimits( q ) );

  if ( !leg_kinematics.isInsideLimits( q ) )
  {
    DOG_LOG_ERR( "setJointAnglesRad: target outside joint limits: q=(%0.2f, %0.2f, %0.2f) deg", RAD2DEG(q.q0), RAD2DEG(q.q1), RAD2DEG(q.q2) );
    return false;
  }

  ff_torques_nm = supportTorquesNm( q );
  actuators.setTorqueFeedForwardNm( ff_torques_nm );

  return actuators.setJointAnglesRad( q );
}

// ------------------------------------------------------------------------------------------------- gravity feed-forward

LegActuatorTorques RobotDog_Leg::supportTorquesNm( phys::JointAngles const& q ) const
{
  if ( support_force_n == 0.0f )
    return LegActuatorTorques();

  // The ground pushes the foot UP with the leg's share of the weight.
  // Level body assumed: the leg frame is parallel to the world frame.
  Real tau_q[3];
  leg_kinematics.footForceToJointTorques( q, Vector3( 0.0f, 0.0f, support_force_n ), tau_q );

  return LegTransmission::jointToActuatorTorques( tau_q[0], tau_q[1], tau_q[2] );
}

void RobotDog_Leg::setSupportForceN( Real fz_n )
{
  support_force_n = std::isfinite( fz_n ) ? fz_n : 0.0f;

  // Nothing commanded yet: the first setJointAnglesRad() picks the load up.
  phys::JointAngles q;
  if ( !actuators.lastCommandedJointAnglesRad( q ) )
    return;

  ff_torques_nm = supportTorquesNm( q );
  actuators.setTorqueFeedForwardNm( ff_torques_nm );
}

bool RobotDog_Leg::waitForAllMotorsTargetAngle()
{
  return actuators.waitForTargetAngles();
}

void RobotDog_Leg::update( Real dt )
{
  actuators.update( dt );
}
