#include "leg_actuators_gim.h"
#include "../dog_platform.h"
#include "MotorState/motor_state.h"
#include "main.h" // HAL_GetTick; TODO(check): adjust to your HAL include
#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>


LegActuatorsGim::LegActuatorsGim( Setup const& setup, RobotDogConfig const& config )
  : enabled ( setup.enabled )

  , cfg0 ( config.abduction )
  , cfg1 ( config.hip )
  , cfg2 ( config.knee )

  , lim0 ( config.abduction.min_angle_deg, config.abduction.max_angle_deg )
  , lim1 ( config.hip      .min_angle_deg, config.hip      .max_angle_deg )
  , lim2 ( config.knee     .min_angle_deg, config.knee     .max_angle_deg )

  , motor0 ( *setup.can, setup.motor0_node_id, cfg0.max_velocity_deg_s, cfg0.max_torque_nm, 9.0f, setup.motor0_angle_addon_deg )        // abduction
  , motor1 ( *setup.can, setup.motor1_node_id, cfg1.max_velocity_deg_s, cfg1.max_torque_nm, 8.0f, setup.motor1_angle_addon_deg, true )  // hip
  , motor2 ( *setup.can, setup.motor2_node_id, cfg2.max_velocity_deg_s, cfg2.max_torque_nm, 8.0f, setup.motor2_angle_addon_deg )        // knee
{
  last_commanded_q.q0 = 0.0f;
  last_commanded_q.q1 = 0.0f;
  last_commanded_q.q2 = 0.0f;
}

void LegActuatorsGim::init()
{
  if ( !enabled )
  {
    DOG_LOG( "LegActuatorsGim::init()  leg disabled, skipping" );
    return;
  }

  DOG_LOG( "LegActuatorsGim::init()" );

  motor0.reset();
  motor0.setLimitsDeg( 200.0f, 20.0f );
  motor0.calibrateEncoderIndex();
  motor0.setModePosition();
  motor0.setStateClosedLoop();

  motor1.reset();
  motor1.setLimitsDeg( 300.0f, 10.0f );
  motor1.setModePosition();
  motor1.setStateClosedLoop();

  motor2.reset();
  motor2.setLimitsDeg( 300.0f, 10.0f );
  motor2.setModePosition();
  motor2.setStateClosedLoop();

  motor0.setAngleDeg( 0 );
  motor1.setAngleDeg( 0 );
  motor2.setAngleDeg( 0 );
}

// --------------------------------------------------------------------
phys::JointAngles LegActuatorsGim::actuatorToJointRad( Real a0_rad, Real a1_rad, Real a2_rad )
{
  phys::JointAngles q;

  q.q0 = a0_rad;
  q.q1 = a1_rad;
  q.q2 = a2_rad - a1_rad;

  return q;
}

void LegActuatorsGim::jointToActuatorRad( phys::JointAngles const& q, Real& a0_rad, Real& a1_rad, Real& a2_rad )
{
  a0_rad = q.q0;
  a1_rad = q.q1;
  a2_rad = q.q1 + q.q2;
}

// --------------------------------------------------------------------
bool LegActuatorsGim::readJointAnglesRad( phys::JointAngles& q )
{
  if ( !enabled )
  {
    q = last_commanded_q;
    return true;
  }

  takeAllMotorsSnapshot();

  MotorState const & m0 = motors_snapshot[motor0.motorId()];
  MotorState const & m1 = motors_snapshot[motor1.motorId()];
  MotorState const & m2 = motors_snapshot[motor2.motorId()];

  const u32 now = HAL_GetTick();
  const u32 MAX_ENCODER_AGE_MS = 100;

  auto encoderIsFresh =
    [now, MAX_ENCODER_AGE_MS]( MotorState const& m )
    {
      return m.encoder.last_t != 0
          && now - m.encoder.last_t <= MAX_ENCODER_AGE_MS;
    };

  if ( !encoderIsFresh(m0) ||
       !encoderIsFresh(m1) ||
       !encoderIsFresh(m2) )
  {
    DOG_LOG_ERR(
      "readJointAnglesRad: stale encoder data: ages %lu %lu %lu ms",
      now - m0.encoder.last_t,
      now - m1.encoder.last_t,
      now - m2.encoder.last_t
    );

    return false;
  }

  const Real a0 = motor0.motorTurnsToJointRad( m0.encoder.pos );
  const Real a1 = motor1.motorTurnsToJointRad( m1.encoder.pos );
  const Real a2 = motor2.motorTurnsToJointRad( m2.encoder.pos );

  q = actuatorToJointRad( a0, a1, a2 );
  return true;
}

void LegActuatorsGim::setJointAnglesRad( phys::JointAngles const& q )
{
  ZgAssert( inRange( q.q0, lim0.min_angle_rad, lim0.max_angle_rad ) );
  ZgAssert( inRange( q.q1, lim1.min_angle_rad, lim1.max_angle_rad ) );
  ZgAssert( inRange( q.q2, lim2.min_angle_rad, lim2.max_angle_rad ) );

  last_commanded_q = q;

  if ( !enabled )
    return;

  Real a0, a1, a2;
  jointToActuatorRad( q, a0, a1, a2 );

  motor0.setAngleRad( a0 );
  motor1.setAngleRad( a1 );
  motor2.setAngleRad( a2 );
}

bool LegActuatorsGim::waitForTargetAngles()
{
  if ( !enabled )
    return true;

  bool res = true;
  if ( !motor0.waitForTargetAngle() ) res = false;
  if ( !motor1.waitForTargetAngle() ) res = false;
  if ( !motor2.waitForTargetAngle() ) res = false;
  return res;
}
