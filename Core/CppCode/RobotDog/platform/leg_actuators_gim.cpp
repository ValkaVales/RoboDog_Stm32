#include "leg_actuators_gim.h"
#include "runtime_motor_health.h"
#include "../dog_platform.h"
#include "../dog_consts.h"
#include "main.h" // HAL_GetTick; TODO(check): adjust to your HAL include
#include <cmath>

/*
// Arms one motor. Deliberately does NOT command any angle: at this point we do not know yet where the zero really is.
static void armMotor( ODriveAxis& motor, Real velocity_deg_s, Real current_A )
{
  motor.reset();
  motor.setLimitsDeg( velocity_deg_s, current_A );
  motor.setModePosition();
  motor.setStateClosedLoop();
}
*/

static MyCan& checkedCan( LegActuatorsGim::Setup const& setup )
{
  // Not an assert: there is nothing to return instead, and without a bus the next line is a hard fault - at least say why.
  if ( setup.can == nullptr )
    logErr( "LegActuatorsGim: Setup::can is not set - no CAN bus for this leg" );

  return *setup.can;
}

static u8 safeNodeId( LegActuatorsGim::Setup const& setup, int configured_node_id, u8 disabled_fallback )
{
  if ( !setup.enabled )
    return disabled_fallback;

  MyAssertRet2( configured_node_id >= 0, disabled_fallback );
  MyAssertRet2( configured_node_id < CAN_NODES_PER_BUS, disabled_fallback );
  return static_cast<u8>(configured_node_id);
}

// Arming: the stand-up ramp itself moves at ARM_TRAJ_VELOCITY_DEG_S, so the drive's velocity limit is only a safety ceiling.
// It must not sit close to the ramp speed: in position mode an ODrive clamps the velocity its position loop asks for to vel_limit,
// and with it the proportional torque. At 60 deg/s (the old 1.5 x 40) that cap was ~1.5 N*m at the joint with the default gains -
// on the floor the legs would stand up on the integrator alone.
static const Real ARM_TRAJ_VELOCITY_DEG_S   =  40.0f;
static const Real ARM_SAFETY_VELOCITY_DEG_S = 300.0f;

// The gravity feed-forward of a standing leg is 3...5 N*m; anything near the full max_torque_nm is a bug upstream, not a load.
static const Real FF_MAX_TORQUE_FRACTION = 0.7f;

// Tracking watch: a drive this far from its target for this long is reported (see monitorTracking()).
// Far above anything normal: the standing sag without feed-forward is 4...5 deg, the lag of a swinging leg about 3 deg.
static const Real TRACKING_WARN_DEG       = 12.0f;
static const u32  TRACKING_WARN_AFTER_MS  =  300;
static const u32  TRACKING_WARN_REPEAT_MS = 2000;

// A Kt outside this range is a missing or mistyped Setup value, not a real drive.
static const Real MIN_PLAUSIBLE_KT_NM_PER_A = 0.2f;
static const Real MAX_PLAUSIBLE_KT_NM_PER_A = 3.0f;

// Wind-up compensation. A transmission softer than this is a mistyped Setup value: the legs measured so far are at 40...75 N*m/rad,
// and at 20 a standing leg would already hide 8 deg in each joint.
static const Real MIN_PLAUSIBLE_STIFFNESS_NM_PER_RAD = 20.0f;

// A drive is never sent further than this ahead of its link. The largest feed-forward that can leave this class
// (FF_MAX_TORQUE_FRACTION of 9 N*m) on the softest plausible leg asks for 18 deg; 5 N*m on a real one for 4...7.
static const Real MAX_WINDUP_RAD = DEG2RAD( 10.0f );


LegActuatorsGim::LegActuatorsGim( Setup const& setup, RobotDogConfig const& config, LegJointConfigs const& joints )
  : enabled ( setup.enabled )

  , cfg0 ( config.actuators.abduction )
  , cfg1 ( config.actuators.hip )
  , cfg2 ( config.actuators.knee )

  , kt0 ( setup.motor0_kt_nm_per_a )
  , kt1 ( setup.motor1_kt_nm_per_a )
  , kt2 ( setup.motor2_kt_nm_per_a )

  , q0_min_deg ( joints.abduction.min_angle_deg ),   q0_max_deg ( joints.abduction.max_angle_deg )
  , q1_min_deg ( joints.hip      .min_angle_deg ),   q1_max_deg ( joints.hip      .max_angle_deg )
  , q2_min_deg ( joints.knee     .min_angle_deg ),   q2_max_deg ( joints.knee     .max_angle_deg )

  , motor0 ( checkedCan(setup), safeNodeId(setup, setup.motor0_node_id, ODriveAxis::NO_NODE_ID), cfg0.max_velocity_deg_s, cfg0.max_torque_nm, cfg0.gear_ratio, setup.motor0_angle_addon_deg, setup.motor0_inverted ) // abduction
  , motor1 ( checkedCan(setup), safeNodeId(setup, setup.motor1_node_id, ODriveAxis::NO_NODE_ID), cfg1.max_velocity_deg_s, cfg1.max_torque_nm, cfg1.gear_ratio, setup.motor1_angle_addon_deg, setup.motor1_inverted ) // hip
  , motor2 ( checkedCan(setup), safeNodeId(setup, setup.motor2_node_id, ODriveAxis::NO_NODE_ID), cfg2.max_velocity_deg_s, cfg2.max_torque_nm, cfg2.gear_ratio, setup.motor2_angle_addon_deg, setup.motor2_inverted ) // knee

  , stiffness_nm_per_rad ( setup.hip_knee_stiffness_nm_per_rad )
  , windup_rad_per_nm    ( setup.hip_knee_stiffness_nm_per_rad >= MIN_PLAUSIBLE_STIFFNESS_NM_PER_RAD ? 1.0f / setup.hip_knee_stiffness_nm_per_rad : 0.0f )
{
  last_commanded_q.q0 = 0.0f;
  last_commanded_q.q1 = 0.0f;
  last_commanded_q.q2 = 0.0f;
}


bool LegActuatorsGim::legacyInit() // legacy: single-leg initialization for manual calibration
{
  if ( !resetHipKnee() || !resetAbduction() )
    return false;

  if ( !enabled )
    return true;

  if ( !motor0.calibrateEncoderIndex()
    || motor0.checkHasFault()
    || !prepareForClosedLoop()
    )
  {
    disarm();
    return false;
  }

  if ( !motor0.setStateClosedLoop()
    || !motor1.setStateClosedLoop()
    || !motor2.setStateClosedLoop()
    || !alignZerosArmed()
    || !confirmHold()
    )
  {
    disarm();
    return false;
  }

  return true;
}

void LegActuatorsGim::nameDrives( char const* leg_name )
{
  motor0.setName( leg_name, "abduction" );
  motor1.setName( leg_name, "hip" );
  motor2.setName( leg_name, "knee" );
}

bool LegActuatorsGim::resetHipKnee()
{
  failed_joint = -1;
  if ( !enabled )
    return true;

  if ( !motor1.reset() ) { failed_joint = 1; return false; }
  if ( !motor2.reset() ) { failed_joint = 2; return false; }
  return true;
}

bool LegActuatorsGim::resetAbduction()
{
  failed_joint = -1;
  if ( !enabled )
    return true;

  if ( !motor0.reset() ) { failed_joint = 0; return false; }
  return true;
}

bool LegActuatorsGim::startAbductionIndexSearch()
{
  failed_joint = -1;
  if ( !enabled )
    return true;

  if ( !motor0.requestEncoderIndexSearch() ) { failed_joint = 0; return false; }
  return true;
}

bool LegActuatorsGim::prepareForClosedLoop()
{
  failed_joint = -1;
  if ( !enabled )
    return true;

  // The four abduction index searches MUST have finished before this phase.
  // IMPORTANT: the motor-side index does NOT provide an absolute OUTPUT zero through the printed 9:1 reduction.
  // Keep the mechanical output reference calibrated separately; do not confuse INDEX_SEARCH with output homing.
  ODriveAxis* const motors[3] = { &motor0, &motor1, &motor2 };
  for ( int j = 0; j < 3; ++j )
    if ( motors[j]->checkHasFault() )
    {
      failed_joint = j;
      return false;
    }

  // Configured while still IDLE. Enabling is deliberately done only after a valid current-position target has been queued.
  if ( !applyArmingLimits() )
    return false; // it has set failed_joint

  for ( int j = 0; j < 3; ++j )
    if ( !motors[j]->setModePosition() )
    {
      failed_joint = j;
      return false;
    }

  if ( !waitForFreshEncoders() )
    return false; // it has set failed_joint

  // NO zero check here: in IDLE, before the first closed loop since power-up, the drives report position 0.0 (alignZerosArmed()).
  // The target queued below is built from those zeros too - harmless: on entering closed loop in position mode the drive replaces
  // its setpoint with its own current position (Controller::control_mode_updated()), and confirmHold() sends the real one.
  return holdCurrentPosition(); // queue a target while IDLE; it sets failed_joint
}

// ODrive 0.5.6 - the ODESC abductions and these GIM6010s alike - fills Get_Encoder_Estimates from the CONTROLLER's position source
// (controller_.pos_estimate_linear_src_), and that source is hooked up to the encoder only when the axis ENTERS closed loop
// (Axis::start_closed_loop_control()). Until the first closed loop since power-up the drive sends position 0.0 and speed 0.0 at 100 Hz,
// however the joint is turned, while odrivetool over USB and Get_Encoder_Count show the truth. A known 0.5.6 regression (0.5.5 sent the
// encoder's own estimate). After the first closed loop the source stays connected, IDLE or not.
// So the zero check - the unwrap by whole output turns and the range check - runs here, once CLOSED_LOOP is confirmed, on real positions.
// Entering closed loop the drive took its own current position as the setpoint: nothing has moved, and if this fails, the caller disarms.
// (Before, it ran in IDLE on the zeros: it only ever checked "0 - addon" against the window, and passed while every addon was small enough.)
bool LegActuatorsGim::alignZerosArmed()
{
  failed_joint = -1;
  if ( !enabled )
    return true;

  // The hip and knee encoders are absolute: a real reading is never exactly 0.0. Wait for the first frame sent after the source was hooked up.
  ODriveAxis* const hk[2] = { &motor1, &motor2 };
  bool real[2] = { false, false };
  const u32 t0 = HAL_GetTick();
  while ( HAL_GetTick() - t0 < 500 && !( real[0] && real[1] ) )
  {
    for ( int k = 0; k < 2; ++k )
    {
      float pos = 0.0f, vel = 0.0f;
      u32   age = 0;
      if ( hk[k]->readRawEstimates( pos, vel, age ) && age < 50 && pos != 0.0f )
        real[k] = true;
    }
    HAL_Delay( 5 );
  }

  for ( int k = 0; k < 2; ++k )
    if ( !real[k] )
    {
      DOG_LOG_ERR( "%s: still sends position 0.0 in closed loop - no real position to check the zero against", hk[k]->tag() );
      failed_joint = k + 1;
      return false;
    }

  if ( !motor1.alignZeroToJointRange( q1_min_deg, q1_max_deg ) )
  {
    failed_joint = 1;
    return false;
  }

  // a2 = q1 + q2: choose the knee unwrap window around actual q1, not around the union of both hip/knee limits (which could exceed 360 deg).
  const Real a1_deg = motor1.curPosDeg( true );
  if ( !motor2.alignZeroToJointRange( a1_deg + q2_min_deg, a1_deg + q2_max_deg ) )
  {
    failed_joint = 2;
    return false;
  }

  return true;
}

bool LegActuatorsGim::requestClosedLoop()
{
  failed_joint = -1;
  if ( !enabled )
    return true;

  // All three go out whatever happens to one of them; the first that failed is the one reported.
  bool ok = true;
  ODriveAxis* const motors[3] = { &motor0, &motor1, &motor2 };
  for ( int j = 0; j < 3; ++j )
    if ( !motors[j]->requestStateClosedLoop() )
    {
      if ( ok )
        failed_joint = j;
      ok = false;
    }
  return ok;
}

bool LegActuatorsGim::confirmHold()
{
  failed_joint = -1;
  if ( !enabled )
    return true;

  return holdCurrentPosition();
}

bool LegActuatorsGim::applyArmingLimits()
{
  return applyLimits( true );
}

bool LegActuatorsGim::applyRunLimits()
{
  return applyLimits( false );
}

bool LegActuatorsGim::applyLimits( bool arming )
{
  failed_joint = -1;
  if ( !enabled )
    return true;

  ODriveAxis*              const motors[3] = { &motor0, &motor1, &motor2 };
  ActuatorConfig const* const cfgs  [3] = { &cfg0,   &cfg1,   &cfg2   };
  Real                  const kts   [3] = { kt0,     kt1,     kt2     };

  // All three Kt are checked before ANY drive gets new limits: no half-configured leg.
  Real current_A[3];

  for ( int i = 0; i < 3; ++i )
  {
    if ( !std::isfinite( kts[i] ) || kts[i] < MIN_PLAUSIBLE_KT_NM_PER_A || kts[i] > MAX_PLAUSIBLE_KT_NM_PER_A )
    {
      DOG_LOG_ERR( "LegActuatorsGim: %s: Kt %0.3f N*m/A not set / implausible - set Setup::motorN_kt_nm_per_a", motors[i]->tag(), kts[i] );
      failed_joint = i;
      return false;
    }

    current_A[i] = cfgs[i]->run_max_torque_nm / kts[i]; // the same for the stand-up: see RobotDogConfig (the knee belts)
  }

  // 0 = no compensation, on purpose. Anything else below the plausible range would send the drives degrees ahead of their links.
  if ( stiffness_nm_per_rad != 0.0f && !( stiffness_nm_per_rad >= MIN_PLAUSIBLE_STIFFNESS_NM_PER_RAD ) )
  {
    DOG_LOG_ERR( "LegActuatorsGim: hip/knee stiffness %0.1f N*m/rad: implausible (0 = off, otherwise at least %0.0f) - check Setup::hip_knee_stiffness_nm_per_rad",
                 stiffness_nm_per_rad, MIN_PLAUSIBLE_STIFFNESS_NM_PER_RAD );
    return false;
  }

  for ( int i = 0; i < 3; ++i )
  {
    const bool ok = arming
      ? motors[i]->setLimitsDeg      ( ARM_TRAJ_VELOCITY_DEG_S, ARM_SAFETY_VELOCITY_DEG_S, current_A[i] )
      : motors[i]->setLimitsDegSimple( cfgs[i]->max_velocity_deg_s,                        current_A[i] );

    if ( !ok )
    {
      failed_joint = i;
      return false;
    }
  }

  DOG_LOG( "LegActuatorsGim: %s limits  abduction %0.1f A (%0.1f N*m)  hip %0.1f A (%0.1f N*m)  knee %0.1f A (%0.1f N*m)",
           arming ? "arming" : "run",
           current_A[0], current_A[0] * kts[0], current_A[1], current_A[1] * kts[1], current_A[2], current_A[2] * kts[2] );

  if ( !arming && windup_rad_per_nm > 0.0f )
    DOG_LOG( "LegActuatorsGim: wind-up compensation  hip / knee %0.0f N*m/rad - targets lead by %0.2f deg per N*m of feed-forward",
             stiffness_nm_per_rad, RAD2DEG( windup_rad_per_nm ) );

  return true;
}

bool LegActuatorsGim::checkRuntimeHealth( u32 now, bool quiet ) const
{
  if ( !enabled )
    return true;

  const ODriveAxis* axes[] = { &motor0, &motor1, &motor2 };
  for ( const ODriveAxis* axis : axes )
  {
    const unsigned slot = axis->motorId();
    MotorState const& m = motors_snapshot[slot];
    if ( !motorRuntimeHealthy( m, now, MAX_ENCODER_AGE_MS, MAX_HEARTBEAT_AGE_MS,
                               static_cast<uint8_t>( ODriveAxisState::CLOSED_LOOP_CONTROL ) ) )
    {
      if ( !quiet )
        DOG_LOG_ERR( "%s: state %u err 0x%lX hb %lu enc %lu ms (slot %u, pos %g, vel %g)",
                     axis->tag(), static_cast<unsigned>( m.heartbeat.axis_state ),
                     static_cast<unsigned long>( m.heartbeat.axis_error ),
                     static_cast<unsigned long>( now - m.heartbeat.last_t ),
                     static_cast<unsigned long>( now - m.encoder.last_t ),
                     slot, static_cast<double>( m.encoder.pos ), static_cast<double>( m.encoder.vel ) );
      return false;
    }
  }
  return true;
}

bool LegActuatorsGim::keepTargetsAlive()
{
  if ( !enabled )
    return true;

  // With the wind-up compensation the drive target of a hold depends on the load as well: the pose stays, the feed-forward
  // fades in, and the hip and the knee drive go ahead of their links together with it.
  if ( windup_rad_per_nm > 0.0f && has_commanded_q )
  {
    LegActuatorAngles const a = driveAnglesFor( last_commanded_q );

    bool ok = true;
    if ( !motor0.streamAngleRad( a.a0, 0.0f, torque_ff.t0, MAX_COMMAND_TX_GAP_MS ) ) ok = false;
    if ( !motor1.streamAngleRad( a.a1, 0.0f, torque_ff.t1, MAX_COMMAND_TX_GAP_MS ) ) ok = false;
    if ( !motor2.streamAngleRad( a.a2, 0.0f, torque_ff.t2, MAX_COMMAND_TX_GAP_MS ) ) ok = false;
    return ok;
  }

  // Targets are always set before CLOSED_LOOP, so cache should be non-empty.
  // The SAME targets go out with the CURRENT feed-forward: in a HOLD the pose never changes, but the load fades in -
  // the drive gets a frame at once when the torque changed, and a rate-limited one when nothing did.
  // This is also what delivers a target that found the TX FIFO full a tick ago (ODriveAxis::streamAngleDeg()).
  bool ok = true;
  if ( !motor0.hasTargetAngle() || !motor0.streamAngleDeg( motor0.targetAngleDeg(), 0.0f, torque_ff.t0, MAX_COMMAND_TX_GAP_MS ) ) ok = false;
  if ( !motor1.hasTargetAngle() || !motor1.streamAngleDeg( motor1.targetAngleDeg(), 0.0f, torque_ff.t1, MAX_COMMAND_TX_GAP_MS ) ) ok = false;
  if ( !motor2.hasTargetAngle() || !motor2.streamAngleDeg( motor2.targetAngleDeg(), 0.0f, torque_ff.t2, MAX_COMMAND_TX_GAP_MS ) ) ok = false;
  return ok;
}

void LegActuatorsGim::monitorTracking( u32 now, char const* leg_name )
{
  if ( !enabled )
    return;

  ODriveAxis const* const motors[3] = { &motor0, &motor1, &motor2 };
  char const*    const names [3] = { "abduction", "hip", "knee" };

  for ( int i = 0; i < 3; ++i )
  {
    ODriveAxis const& motor = *motors[i];

    // Actuator OUTPUT angles on both sides (for the knee that is a2 = q1 + q2), from the snapshot the caller took.
    const float target_deg = motor.targetAngleDeg();
    const float actual_deg = motor.curPosDeg( false );
    const float error_deg  = actual_deg - target_deg;

    // Written so that a NaN counts as "fine": stale or broken feedback is the health check's business, not ours.
    const bool is_far = motor.hasTargetAngle() && std::fabs( error_deg ) > TRACKING_WARN_DEG;

    if ( !is_far )
    {
      tracking_bad_since_ms[i] = 0;
      continue;
    }

    if ( tracking_bad_since_ms[i] == 0 )
      tracking_bad_since_ms[i] = now ? now : 1; // 0 means "not far"

    const u32 far_for_ms = now - tracking_bad_since_ms[i];
    if ( far_for_ms < TRACKING_WARN_AFTER_MS )
      continue;

    if ( tracking_last_warn_ms[i] != 0 && now - tracking_last_warn_ms[i] < TRACKING_WARN_REPEAT_MS )
      continue;

    tracking_last_warn_ms[i] = now ? now : 1;

    DOG_LOG_ERR( "Tracking: %s %s %+0.1f deg off for %lu ms (target %0.1f, actual %0.1f)",
                 leg_name, names[i], static_cast<double>( error_deg ), static_cast<unsigned long>( far_for_ms ),
                 static_cast<double>( target_deg ), static_cast<double>( actual_deg ) );
  }
}

void LegActuatorsGim::retryDisarm( u32 now, int& out_armed, int& out_silent )
{
  if ( !enabled )
    return;

  ODriveAxis* const motors[3] = { &motor0, &motor1, &motor2 };

  for ( ODriveAxis* motor : motors )
  {
    if ( motor->isIdleInSnapshot( now ) )
      continue;

    MotorState const& m = motors_snapshot[motor->motorId()];
    const bool heard = m.heartbeat.last_t != 0 && now - m.heartbeat.last_t <= MAX_HEARTBEAT_AGE_MS;

    if ( heard )
      ++out_armed;
    else
      ++out_silent;

    motor->requestStateIdle( true ); // quiet: this repeats several times a second
  }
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
  return m.encoder.last_t != 0
      && now - m.encoder.last_t <= MAX_ENCODER_AGE_MS
      && m.heartbeat.last_t != 0
      && now - m.heartbeat.last_t <= MAX_HEARTBEAT_AGE_MS
      && m.heartbeat.axis_error == 0
      && std::isfinite( m.encoder.pos )
      && std::isfinite( m.encoder.vel );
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
    // The first stale drive by its name; the ages of all three after it.
    ODriveAxis const& stale = !encoderIsFresh( now, m0 ) ? motor0 : !encoderIsFresh( now, m1 ) ? motor1 : motor2;
    DOG_LOG_ERR(
      "%s: stale encoder data - ages abduction %lu, hip %lu, knee %lu ms (readJointAnglesRad)",
      stale.tag(),
      now - m0.encoder.last_t,
      now - m1.encoder.last_t,
      now - m2.encoder.last_t
    );

    return false;
  }

  // The hip and the knee drive stand ahead of their links by the wind-up they were sent with (see driveAnglesFor()).
  const Real a0 = motor0.motorTurnsToJointRad( m0.encoder.pos );
  const Real a1 = motor1.motorTurnsToJointRad( m1.encoder.pos ) - windupRad( torque_ff.t1 );
  const Real a2 = motor2.motorTurnsToJointRad( m2.encoder.pos ) - windupRad( torque_ff.t2 );

  q = LegTransmission::actuatorToJointRad( LegActuatorAngles{ a0, a1, a2 } );
  return true;
}

bool LegActuatorsGim::readDriveTorquesNm( LegActuatorTorques& out_tau, u32 max_age_ms ) const
{
  if ( !enabled )
    return false;

  const u32 now = HAL_GetTick();

  IqState const& i0 = motors_snapshot[motor0.motorId()].iq;
  IqState const& i1 = motors_snapshot[motor1.motorId()].iq;
  IqState const& i2 = motors_snapshot[motor2.motorId()].iq;

  auto fresh = [now, max_age_ms]( IqState const& s ) { return s.last_t != 0 && now - s.last_t <= max_age_ms && std::isfinite( s.measured ); };

  if ( !fresh( i0 ) || !fresh( i1 ) || !fresh( i2 ) )
    return false;

  out_tau.t0 = i0.measured * kt0;
  out_tau.t1 = i1.measured * kt1;
  out_tau.t2 = i2.measured * kt2;
  return true;
}

Real LegActuatorsGim::windupRad( Real torque_ff_nm ) const
{
  const Real lead = torque_ff_nm * windup_rad_per_nm;
  return ( lead > MAX_WINDUP_RAD ) ? MAX_WINDUP_RAD : ( lead < -MAX_WINDUP_RAD ) ? -MAX_WINDUP_RAD : lead;
}

// The drive pushes its link through a spring: to hold the link at q against the torque t, the drive itself must stand at q + t / stiffness.
// The torque is the feed-forward - what the plan expects this leg to carry at this pose - so a foot in the air (no load, no feed-forward)
// gets no lead, and a straight leg (the load passes through the joints, no torque) gets none either.
LegActuatorAngles LegActuatorsGim::driveAnglesFor( phys::JointAngles const& q ) const
{
  LegActuatorAngles a = LegTransmission::jointToActuatorRad( q );
  a.a1 += windupRad( torque_ff.t1 );
  a.a2 += windupRad( torque_ff.t2 );
  return a;
}

bool LegActuatorsGim::setJointAnglesRad( phys::JointAngles const& q )
{
  if ( !enabled )
  {
    last_commanded_q = q;
    has_commanded_q  = true;
    return true;
  }

  LegActuatorAngles const a = driveAnglesFor( q );

  // Send all commands and report any partial failure.
  // A frame that found the TX FIFO full is NOT a failure yet: the drive object remembers the target and the next call -
  // the next tick, or keepTargetsAlive() in a hold - sends it. Only MAX_COMMAND_TX_GAP_MS without a single frame is (dog_consts.h).
  bool ok = true;
  if ( !motor0.streamAngleRad( a.a0, 0.0f, torque_ff.t0, MAX_COMMAND_TX_GAP_MS ) ) ok = false;
  if ( !motor1.streamAngleRad( a.a1, 0.0f, torque_ff.t1, MAX_COMMAND_TX_GAP_MS ) ) ok = false;
  if ( !motor2.streamAngleRad( a.a2, 0.0f, torque_ff.t2, MAX_COMMAND_TX_GAP_MS ) ) ok = false;

  if ( ok )
  {
    last_commanded_q = q;
    has_commanded_q  = true;
  }

  return ok;
}

static Real clampFeedForward( Real tau_nm, ActuatorConfig const& cfg )
{
  if ( !std::isfinite( tau_nm ) )
    return 0.0f;

  const Real limit = FF_MAX_TORQUE_FRACTION * cfg.max_torque_nm;
  return ( tau_nm > limit ) ? limit : ( tau_nm < -limit ) ? -limit : tau_nm;
}

void LegActuatorsGim::setTorqueFeedForwardNm( LegActuatorTorques const& tau )
{
  // ODriveAxis applies the per-drive inversion and the gear ratio; here everything is still in the actuator frame.
  torque_ff.t0 = clampFeedForward( tau.t0, cfg0 );
  torque_ff.t1 = clampFeedForward( tau.t1, cfg1 );
  torque_ff.t2 = clampFeedForward( tau.t2, cfg2 );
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

  // Which of them: the first stale one is the one reported (failed_joint), all of them are named in the log.
  const u32 now = HAL_GetTick();
  MotorState const* const ms[3] = { &m0, &m1, &m2 };
  ODriveAxis const*    const motors[3] = { &motor0, &motor1, &motor2 };
  failed_joint = -1;
  for ( int j = 0; j < 3; ++j )
    if ( !encoderIsFresh( now, *ms[j] ) )
    {
      if ( failed_joint < 0 )
        failed_joint = j;
      DOG_LOG_ERR( "LegActuatorsGim: %s - no fresh encoder data within %lu ms", motors[j]->tag(), timeout_ms );
    }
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

  ODriveAxis* const motors[3] = { &motor0, &motor1, &motor2 };
  for ( int j = 0; j < 3; ++j )
    if ( !motors[j]->setModePosition() )
    {
      DOG_LOG_ERR( "%s: setModePosition() FAILED", motors[j]->tag() );
      failed_joint = j;
      return false;
    }

  // A fresh hold starts WITHOUT feed-forward: it is the start-up and re-arming path, and RobotDog fades the load in afterwards.
  torque_ff = LegActuatorTorques();

  // All three go out whatever happens to one of them; the first that failed is the one reported.
  const Real a_deg[3] = { a0_deg, a1_deg, a2_deg };
  bool ok = true;
  for ( int j = 0; j < 3; ++j )
    if ( !motors[j]->setAngleDeg( a_deg[j] ) )
    {
      if ( ok )
        failed_joint = j;
      ok = false;
    }

  if ( ok )
  {
    last_commanded_q = LegTransmission::actuatorToJointRad( LegActuatorAngles{ DEG2RAD(a0_deg), DEG2RAD(a1_deg), DEG2RAD(a2_deg) } );
    has_commanded_q  = true;
  }

  return ok;
}

void LegActuatorsGim::disarm()
{
  if ( !enabled )
    return;

  // A re-armed leg must not inherit a stale load.
  torque_ff = LegActuatorTorques();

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
    DOG_LOG_ERR( "Slow move: invalid velocity %0.3f deg/s (moveToJointAnglesSlowly)", velocity_deg_s );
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
      DOG_LOG_ERR( "Slow move: command failed at step %d/%d (moveToJointAnglesSlowly)", i, steps );
      return false;
    }

    HAL_Delay( STEP_MS );
  }

  if ( !setJointAnglesRad( target_q ) )
    return false;

  return waitForTargetAngles();
}

