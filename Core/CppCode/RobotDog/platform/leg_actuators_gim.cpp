#include "leg_actuators_gim.h"
#include "../dog_platform.h"
#include "MotorState/motor_state.h"
#include "main.h" // HAL_GetTick; TODO(check): adjust to your HAL include
#include <cmath>

/*
// Arms one motor. Deliberately does NOT command any angle: at this point we do not know yet where the zero really is.
static void armMotor( Gim6010& motor, Real velocity_deg_s, Real current_A )
{
  motor.reset();
  motor.setLimitsDeg( velocity_deg_s, current_A );
  motor.setModePosition();
  motor.setStateClosedLoop();
}
*/

static MyCan& checkedCan( LegActuatorsGim::Setup const& setup )
{
  MyAssert( setup.can != nullptr );
  return *setup.can;
}

static u8 safeNodeId( LegActuatorsGim::Setup const& setup, int configured_node_id, u8 disabled_fallback )
{
  if ( !setup.enabled )
    return disabled_fallback;

  MyAssert( configured_node_id >= 1 );
  MyAssert( configured_node_id <= MOTORS_COUNT );
  return static_cast<u8>(configured_node_id);
}

// Configures a motor while it is still IDLE. Enabling is deliberately done
// only after a valid current-position target has been queued.
static bool prepareMotor( Gim6010& motor, Real velocity_deg_s, Real current_A )
{
  return motor.setLimitsDeg( velocity_deg_s, current_A )
      && motor.setModePosition();
}


LegActuatorsGim::LegActuatorsGim( Setup const& setup, RobotDogConfig const& config )
  : enabled ( setup.enabled )

  , cfg0 ( config.actuators.abduction )
  , cfg1 ( config.actuators.hip )
  , cfg2 ( config.actuators.knee )

  , q0_min_deg ( config.joints.abduction.min_angle_deg ),   q0_max_deg ( config.joints.abduction.max_angle_deg )
  , q1_min_deg ( config.joints.hip      .min_angle_deg ),   q1_max_deg ( config.joints.hip      .max_angle_deg )
  , q2_min_deg ( config.joints.knee     .min_angle_deg ),   q2_max_deg ( config.joints.knee     .max_angle_deg )

  , motor0 ( checkedCan(setup), safeNodeId(setup, setup.motor0_node_id, 255), cfg0.max_velocity_deg_s, cfg0.max_torque_nm, cfg0.gear_ratio, setup.motor0_angle_addon_deg, cfg0.inverted ) // abduction
  , motor1 ( checkedCan(setup), safeNodeId(setup, setup.motor1_node_id, 255), cfg1.max_velocity_deg_s, cfg1.max_torque_nm, cfg1.gear_ratio, setup.motor1_angle_addon_deg, cfg1.inverted ) // hip
  , motor2 ( checkedCan(setup), safeNodeId(setup, setup.motor2_node_id, 255), cfg2.max_velocity_deg_s, cfg2.max_torque_nm, cfg2.gear_ratio, setup.motor2_angle_addon_deg, cfg2.inverted ) // knee
{
  last_commanded_q.q0 = 0.0f;
  last_commanded_q.q1 = 0.0f;
  last_commanded_q.q2 = 0.0f;
}


bool LegActuatorsGim::init()
{
  if ( !enabled )
  {
    DOG_LOG( "LegActuatorsGim::init()  leg disabled, skipping" );
    return true;
  }

  DOG_LOG( "LegActuatorsGim::init()" );

  // Arming limits are slow and weak on purpose.
  // Full limits go on only once we know the pose is right -- see moveToJointAnglesSlowly() / the caller.
  const Real ARM_VELOCITY_DEG_S       = 40.0f;
  const Real ABDUCTION_RUN_CURRENT_A  = 10.0f;
  const Real ARM_CURRENT_A            = 10.0f;

  // ---------------------------------------------------------------- abduction: LA8308 + ODESC
  // Incremental encoder BEFORE the printed 9:1 gearbox, no index_offset reference to the output.
  // ENCODER_INDEX_SEARCH must run BEFORE closed loop and needs up to one motor revolution (40 deg at the output) of free travel.
  // calibration_lockin.current on the ODESC is set low enough that stalling against a stop cannot break the printed gears -- see the config notes.
  if ( !motor0.reset() )
  {
    DOG_LOG_ERR( "abduction: reset failed" );
    return false;
  }

  if ( !motor0.calibrateEncoderIndex() )
  {
    DOG_LOG_ERR( "abduction: ENCODER_INDEX_SEARCH did not complete" );
    return false;
  }

  if ( motor0.checkHasFault() )
  {
    DOG_LOG_ERR( "abduction: axis_error 0x%lX after index search - most likely the joint was sitting against a stop and the lockin sweep could not turn it."
                 " Move the leg to the middle of its travel and power-cycle.",
                 motor0.getAxisError() );
    return false;
  }

  // ---------------------------------------------------------------- hip & knee: GIM6010-8 DE
  if ( !motor1.reset()
    || !motor2.reset()
    )
  {
    DOG_LOG_ERR( "hip/knee: reset failed" );
    disarm();
    return false;
  }

  // Keep every axis IDLE while we read and unwrap its absolute position.
  if ( !prepareMotor( motor0, ARM_VELOCITY_DEG_S, ABDUCTION_RUN_CURRENT_A )
    || !prepareMotor( motor1, ARM_VELOCITY_DEG_S, ARM_CURRENT_A )
    || !prepareMotor( motor2, ARM_VELOCITY_DEG_S, ARM_CURRENT_A )
    )
  {
    DOG_LOG_ERR( "LegActuatorsGim::init(): failed to configure motors" );
    disarm();
    return false;
  }

  if ( !waitForFreshEncoders() )
  {
    disarm();
    return false;
  }

  // 1. Unwrap ONLY the GIMs while all axes are still IDLE.
  //    motor0 has no absolute reference at all: after index search its zero is defined modulo one motor revolution = 40 deg at the output,
  //    while the joint range is 213 deg. Its zero comes from homeAbduction(), not from unwrapping.
  if ( !motor1.alignZeroToJointRange( q1_min_deg, q1_max_deg ) )
  {
    disarm();
    return false;
  }

  // 2. The knee window must be centered on the MEASURED hip angle: a2 = q1 + q2,
  //    and the naive box [q1min+q2min .. q1max+q2max] is 420 deg -- wider than one output revolution, so it is not resolvable.
  //    Relative to a1 it is just 270 deg.
  const Real a1_deg = motor1.curPosDeg( true );   // hip already unwrapped -> trustworthy

  if ( !motor2.alignZeroToJointRange( a1_deg + q2_min_deg, a1_deg + q2_max_deg ) )
  {
    disarm();
    return false;
  }

  // 3. Queue the current position as the first controller target while IDLE.
  if ( !holdCurrentPosition() )
  {
    DOG_LOG_ERR( "LegActuatorsGim::init(): could not queue current-position hold" );
    disarm();
    return false;
  }

  // 4. Only now energize the motors. No axis can jump toward a stale/default input_pos.
  if ( !motor0.setStateClosedLoop()
    || !motor1.setStateClosedLoop()
    || !motor2.setStateClosedLoop()
    )
  {
    DOG_LOG_ERR( "LegActuatorsGim::init(): failed to enter closed loop" );
    disarm();
    return false;
  }

  // setStateClosedLoop() invalidates the local command cache, so re-send the same safe hold after the state transition.
  if ( !holdCurrentPosition() )
  {
    DOG_LOG_ERR( "LegActuatorsGim::init(): could not confirm current-position hold" );
    disarm();
    return false;
  }

  DOG_LOG( "LegActuatorsGim::init() OK   q0 %0.2f   a1 %0.2f   a2 %0.2f deg", motor0.curPosDeg( true ), motor1.curPosDeg( true ), motor2.curPosDeg( true ) );
  return true;
}

/*
bool LegActuatorsGim::homeAbduction()
{
  if ( !enabled )
    return true;

  HomingConfig cfg;
  cfg.detect                         = HomingDetect::BOTH;
  cfg.dir                            = -1.0f;                        // toward the negative stop
  cfg.stop_angle_deg                 = ABDUCTION_STOP_ANGLE_DEG;     // measure once, see below
  cfg.index_phase_motor_turns        =   0.0f;                       // index sits at whole motor turns
  cfg.homing_velocity_deg_s          =  12.0f;
  cfg.push_current_A                 =   2.0f;                       // ~1.4 N*m at the output
  cfg.stall_current_A                =   1.4f;
  cfg.run_current_A                  = ABDUCTION_RUN_CURRENT_A;
  cfg.run_velocity_limit_deg_s       =  60.0f;
  cfg.post_home_velocity_limit_deg_s =  40.0f;
  cfg.stall_velocity_deg_s           =   3.0f;
  cfg.stall_dwell_ms                 = 250;
  cfg.min_travel_deg                 =   5.0f;
  cfg.max_travel_deg                 = 280.0f;

  return motor0.homeToHardStop( cfg );
}
*/

/*
bool LegActuatorsGim::init()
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
*/

// --------------------------------------------------------------------
bool LegActuatorsGim::encoderIsFresh( u32 now, MotorState const& m )
{
  const u32 MAX_ENCODER_AGE_MS = 100;

  return m.encoder.last_t != 0
      && now - m.encoder.last_t <= MAX_ENCODER_AGE_MS
      //&& m.heartbeat.last_t != 0
      //&& now - m.heartbeat.last_t <= 300
      //&& m.heartbeat.axis_error == 0
      //&& std::isfinite( m.encoder.pos )
      //&& std::isfinite( m.encoder.vel )
      ;
};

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

  if ( !encoderIsFresh( now, m0 )
    || !encoderIsFresh( now, m1 )
    || !encoderIsFresh( now, m2 )
    )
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

  q = LegTransmission::actuatorToJointRad( LegActuatorAngles{ a0, a1, a2 } );
  return true;
}

bool LegActuatorsGim::setJointAnglesRad( phys::JointAngles const& q )
{
  if ( !enabled )
  {
    last_commanded_q = q;
    return true;
  }

  LegActuatorAngles const a = LegTransmission::jointToActuatorRad( q );

  // Send all commands and report any partial failure. The GIM command cache
  // now keeps failed transmissions retryable on the next control tick.
  bool ok = true;
  if ( !motor0.setAngleRad( a.a0 ) ) ok = false;
  if ( !motor1.setAngleRad( a.a1 ) ) ok = false;
  if ( !motor2.setAngleRad( a.a2 ) ) ok = false;

  if ( ok )
    last_commanded_q = q;

  return ok;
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

// --------------------------------------------------------------------------------------------------

bool LegActuatorsGim::waitForFreshEncoders( u32 timeout_ms )
{
  const u32 t0 = HAL_GetTick();

  MotorState const & m0 = motors_snapshot[motor0.motorId()];
  MotorState const & m1 = motors_snapshot[motor1.motorId()];
  MotorState const & m2 = motors_snapshot[motor2.motorId()];

  while ( HAL_GetTick() - t0 < timeout_ms )
  {
    takeAllMotorsSnapshot();

    const u32 now = HAL_GetTick();

    if ( encoderIsFresh( now, m0 )
      && encoderIsFresh( now, m1 )
      && encoderIsFresh( now, m2 )
      )
    {
      return true;
    }

    HAL_Delay( 5 );
  }

  DOG_LOG_ERR( "LegActuatorsGim: no fresh encoder data within %lu ms", timeout_ms );
  return false;
}

bool LegActuatorsGim::holdCurrentPosition()
{
  if ( !enabled )
    return true;

  if ( !waitForFreshEncoders( 500 ) )
    return false;

  takeAllMotorsSnapshot();

  const Real a0_deg = motor0.curPosDeg( false );
  const Real a1_deg = motor1.curPosDeg( false );
  const Real a2_deg = motor2.curPosDeg( false );

  if ( !motor0.setModePosition()
    || !motor1.setModePosition()
    || !motor2.setModePosition()
    )
  {
    DOG_LOG_ERR( "setModePosition() FAILED" );
    return false;
  }

  bool ok = true;
  if ( !motor0.setAngleDeg( a0_deg ) ) ok = false;
  if ( !motor1.setAngleDeg( a1_deg ) ) ok = false;
  if ( !motor2.setAngleDeg( a2_deg ) ) ok = false;

  if ( ok )
    last_commanded_q = LegTransmission::actuatorToJointRad( LegActuatorAngles{ DEG2RAD(a0_deg), DEG2RAD(a1_deg), DEG2RAD(a2_deg) } );

  return ok;
}

void LegActuatorsGim::disarm()
{
  if ( !enabled )
    return;

  // Fire all three first, verify after: getting the command out matters more than confirming it.
  motor0.requestStateIdle();
  motor1.requestStateIdle();
  motor2.requestStateIdle();
}

// Replaces the old blind setAngleDeg(0) x3.
bool LegActuatorsGim::moveToJointAnglesSlowly( phys::JointAngles const& target_q, Real velocity_deg_s )
{
  if ( !std::isfinite( velocity_deg_s ) || velocity_deg_s <= EPSILON )
  {
    DOG_LOG_ERR( "moveToJointAnglesSlowly: invalid velocity %0.3f deg/s", velocity_deg_s );
    return false;
  }

  if ( !enabled )
  {
    last_commanded_q = target_q;
    return true;
  }

  phys::JointAngles q_start;
  if ( !readJointAnglesRad( q_start ) )
  {
    DOG_LOG_ERR( "moveToJointAnglesSlowly: no feedback" );
    return false;
  }

  const Real d0 = target_q.q0 - q_start.q0;
  const Real d1 = target_q.q1 - q_start.q1;
  const Real d2 = target_q.q2 - q_start.q2;

  const LegActuatorAngles start_a  = LegTransmission::jointToActuatorRad( q_start );
  const LegActuatorAngles target_a = LegTransmission::jointToActuatorRad( target_q );
  const Real max_delta_rad = max3(
    fabsf( target_a.a0 - start_a.a0 ),
    fabsf( target_a.a1 - start_a.a1 ),
    fabsf( target_a.a2 - start_a.a2 )
  );

  const u32  STEP_MS  = 20;
  const Real step_rad = DEG2RAD( velocity_deg_s ) * ( Real(STEP_MS) / 1000.0f );
  const int  steps    = 1 + (int)( max_delta_rad / step_rad );

  for ( int i = 1; i <= steps; ++i )
  {
    const Real t = Real(i) / Real(steps);

    phys::JointAngles q;
    q.q0 = q_start.q0 + t * d0;
    q.q1 = q_start.q1 + t * d1;
    q.q2 = q_start.q2 + t * d2;

    if ( !setJointAnglesRad( q ) )
    {
      DOG_LOG_ERR( "moveToJointAnglesSlowly: command failed at step %d/%d", i, steps );
      return false;
    }

    HAL_Delay( STEP_MS );
  }

  if ( !setJointAnglesRad( target_q ) )
    return false;

  return waitForTargetAngles();
}

