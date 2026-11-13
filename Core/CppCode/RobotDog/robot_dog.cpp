#include "robot_dog.h"
#include "leg_transmission.h"
#include <array>
#include <cmath>
#include <cstdio>
#include <algorithm>

#if defined(DOG_PLATFORM_STM32)
#include <MotorState/motor_state.h>
#include "main.h"
#endif


RobotDog::RobotDog( RobotDogSetup const& setup, RobotDogConfig const& config, RobotMovingMode moving_mode )
  : config ( config )

  , gait   ( DogGaitType::WALK1 )

  , moving_mode ( moving_mode )

  , leg_fl ( "Front Left" , this->config.leg_origin_fl_mm, setup.leg_fl, this->config, this->config.legJoints( DogLegId::FrontLeft  ), this->config.front_knee )
  , leg_fr ( "Front Right", this->config.leg_origin_fr_mm, setup.leg_fr, this->config, this->config.legJoints( DogLegId::FrontRight ), this->config.front_knee )
  , leg_rl ( "Rear Left"  , this->config.leg_origin_rl_mm, setup.leg_rl, this->config, this->config.legJoints( DogLegId::RearLeft   ), this->config.rear_knee  )
  , leg_rr ( "Rear Right" , this->config.leg_origin_rr_mm, setup.leg_rr, this->config, this->config.legJoints( DogLegId::RearRight  ), this->config.rear_knee  )

  , legs { &leg_fl, &leg_fr, &leg_rl, &leg_rr }

  , simple_jump_controller ( leg_fl, leg_fr, leg_rl, leg_rr )
  , slow_squat_controller  ( leg_fl, leg_fr, leg_rl, leg_rr )

  , is_faulted ( false )
  , dt_sum_s ( 0.0 )
  , gravity_ff_level ( 0.0f )
  , gravity_ff_reported ( false )
  , has_joint_offsets ( false )
{
  for ( int i = 0; i < JOINTS_COUNT; ++i )
    joint_offsets_rad[i] = 0.0f;

  last_error[0] = '\0';
}

RobotDog::~RobotDog()
{
}


void RobotDog::setMovingMode( RobotMovingMode mode )
{
  DOG_LOG( "RobotDog::setMovingMode( %d : %s )", (int)mode, modeName( mode ) );
  moving_mode = mode;
}

bool RobotDog::fail( char const* what, char const* leg_name )
{
  DOG_LOG_ERR( "RobotDog: %s FAILED (leg %s) - disarming everything", what, leg_name );

  // Keep the FIRST cause: everything after it is a consequence.
  if ( !is_faulted )
    snprintf( last_error, sizeof(last_error), "%s (leg %s)", what, leg_name );

  disarmAllLegs();
  is_faulted = true;
  transition.active = false;
  return false;
}

// Four-leg startup is a staged *robot* operation, not four blocking leg.init() calls.
// The loops below do NOT require an RTOS: IRQs keep updating the 12 motor states.
bool RobotDog::init()
{
  DOG_LOG( "\nRobotDog::init() -------------" );

  // The gait needs the leg pivots to rotate foot targets about the body centre (slope adaptation).
  // Origins are DESIGN-frame millimetres; the gait works in metres about the same origin,
  // and the body-attitude rotation only cares about the offsets between legs, so no CoM correction here.
  {
    std::array<Vector3, LEGS_COUNT> origins;
    origins[ (int)DogLegId::FrontLeft  ] = leg_fl.legOriginBodyMm() / MILLIMETERS_IN_METER;
    origins[ (int)DogLegId::FrontRight ] = leg_fr.legOriginBodyMm() / MILLIMETERS_IN_METER;
    origins[ (int)DogLegId::RearLeft   ] = leg_rl.legOriginBodyMm() / MILLIMETERS_IN_METER;
    origins[ (int)DogLegId::RearRight  ] = leg_rr.legOriginBodyMm() / MILLIMETERS_IN_METER;
    gait.setLegOrigins( origins );
  }

#if 0
  // The calibrations need the leg in closed loop, and the staged start below has not run yet.
  if ( !leg_fl.legacyInit() )
    return fail( "legacyInit() for calibration", leg_fl.name() );

  RobotDog_Leg::HipZeroCalibParams hp;
  //hp.q1_at_mid_deg     = 15.0f;   // <- insert after the measuring pass
  //hp.expected_span_deg = 150.0f;  // <- and this too

  if ( !leg_fl.calibrateHipZero( hp ) )
    return fail( "hip zero calibration", leg_fl.name() );

  // One-time, on a stand, to remove expected_span_deg and the new addon:
  RobotDog_Leg::ShinZeroCalibParams p;
  p.expected_span_deg  = 0.0f;   // first, measuring run
  p.max_zero_shift_deg = 0.0f;

  if ( !leg_fl.calibrateShinZero( p ) )
    return fail( "shin zero calibration", leg_fl.name() );
#endif

#if 0
  // Free moving leg
  RobotDog_Leg::FreeJogParams jog;
  leg_fl.jogFree( jog );
  return true;
#endif

#if defined(DOG_PLATFORM_STM32)
  // Phase 1: reset and confirm IDLE on all 8 hip/knee motors.
  DOG_LOG( "---- Startup 1/6: reset hip/knee on every leg" );
  for ( RobotDog_Leg* leg : legs )
    if ( !leg->motors().resetHipKnee() )
      return fail( "reset hip/knee", leg->name() );

  // Abduction controllers also need to be reset before starting calibration.
  DOG_LOG( "---- Startup 2/6: reset all abduction motors" );
  for ( RobotDog_Leg* leg : legs )
    if ( !leg->motors().resetAbduction() )
      return fail( "reset abduction", leg->name() );

  // Phase 2: *issue* all index commands, without waiting after each request.
  // We require the heartbeat transition INDEX_SEARCH -> IDLE after the command.
  u32 previous_hb_time[LEGS_COUNT] = {};
  //bool index_search_seen[LEGS_COUNT] = {};
  bool index_search_finished[LEGS_COUNT] = {};

  takeAllMotorsSnapshot();

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( leg->isActive() )
      previous_hb_time[i] = motors_snapshot[leg->abduction().motorId()].heartbeat.last_t;
  }

  DOG_LOG( "---- Startup 3/6: launching four abduction index searches" );
  for ( RobotDog_Leg* leg : legs )
  {
    if ( !leg->motors().startAbductionIndexSearch() )
      return fail( "start index search", leg->name() );
  }

  // Phase 3: a SINGLE deadline for all four axes. No serial 10s waits.
  const u32 index_t0 = HAL_GetTick();
  while ( HAL_GetTick() - index_t0 < 12000 )
  {
    takeAllMotorsSnapshot();
    const u32 now = HAL_GetTick();
    bool all_done = true;

    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      RobotDog_Leg* leg = legs[i];
      if ( !leg->isActive() )
        continue;

      const MotorState& m = motors_snapshot[leg->abduction().motorId()];

      if ( m.heartbeat.last_t != 0 && now - m.heartbeat.last_t <= MAX_HEARTBEAT_AGE_MS )
      {
        if ( m.heartbeat.axis_error != 0 )
        {
          DOG_LOG_ERR( "Index search %s: axis error 0x%08lX", leg->name(), m.heartbeat.axis_error );
          return fail( "index search fault", leg->name() );
        }

        if ( m.heartbeat.last_t != previous_hb_time[i] )
        {
          //if ( m.heartbeat.axis_state == (u8)Gim6010_AxisState::ENCODER_INDEX_SEARCH )
          //  index_search_seen[i] = true;

          if ( /*index_search_seen[i] &&*/ m.heartbeat.axis_state == (u8)Gim6010_AxisState::IDLE )
            index_search_finished[i] = true;
        }
      }

      if ( !index_search_finished[i] )
        all_done = false;
    }

    if ( all_done )
      break;

    HAL_Delay( 10 );
  }

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( leg->isActive() && !index_search_finished[i] )
    {
      DOG_LOG_ERR( "Index timeout %s (index_search_finished: %u)", leg->name(), (unsigned)index_search_finished[i] );
      return fail( "wait for all index searches", leg->name() );
    }
  }

  // Phase 4: no axis is armed yet. Set low current/speed limits, unwrap
  // absolute GIM encoders with the appropriate FRONT/REAR limits, hold pos.
  DOG_LOG( "---- Startup 4/6: configure 12 motors while IDLE" );
  for ( RobotDog_Leg* leg : legs )
    if ( !leg->motors().prepareForClosedLoop() )
      return fail( "prepare closed loop", leg->name() );

  // Phase 5: issue all 12 CLOSED_LOOP requests and wait for all collectively.
  takeAllMotorsSnapshot();
  u32 previous_closed_hb[MOTORS_COUNT] = {};
  for ( RobotDog_Leg* leg : legs )
    if ( leg->isActive() )
    {
      Gim6010* motors3[3] = { &leg->abduction(), &leg->hip(), &leg->knee() };
      for ( Gim6010* motor : motors3 )
        previous_closed_hb[motor->motorId()] = motors_snapshot[motor->motorId()].heartbeat.last_t;
    }

  DOG_LOG( "---- Startup 5/6: enabling 12 motors" );
  for ( RobotDog_Leg* leg : legs )
    if ( !leg->motors().requestClosedLoop() )
      return fail( "request closed loop", leg->name() );

  bool all_armed = false;
  const u32 arm_t0 = HAL_GetTick();
  while ( HAL_GetTick() - arm_t0 < 3500 )
  {
    takeAllMotorsSnapshot();

    const u32 now = HAL_GetTick();
    all_armed = true;

    for ( RobotDog_Leg* leg : legs )
    {
      if ( !leg->isActive() )
        continue;

      Gim6010* motors3[3] = { &leg->abduction(), &leg->hip(), &leg->knee() };

      for ( Gim6010* motor : motors3 )
      {
        const u8 id = motor->motorId();
        const auto& hb = motors_snapshot[id].heartbeat;

        if ( hb.last_t != 0
          && now - hb.last_t <= MAX_HEARTBEAT_AGE_MS
          && hb.axis_error != 0
          )
        {
          DOG_LOG_ERR( "Arm fault: motor slot %u error 0x%08lX", (unsigned)id, hb.axis_error );
          return fail( "arm fault", leg->name() );
        }

        if ( hb.last_t == previous_closed_hb[id]
          || hb.last_t == 0
          || now - hb.last_t > MAX_HEARTBEAT_AGE_MS
          || hb.axis_state != (u8)Gim6010_AxisState::CLOSED_LOOP_CONTROL
          )
        {
          all_armed = false;
        }
      }
    }

    if ( all_armed )
      break;

    HAL_Delay( 10 );
  }

  if ( !all_armed )
    return fail( "wait for 12 motors closed loop", "-" );

  // setStateClosedLoop invalidates command caches. Refresh hold targets before moving.
  for ( RobotDog_Leg* leg : legs )
    if ( !leg->motors().confirmHold() )
      return fail( "confirm hold", leg->name() );

  for ( RobotDog_Leg* leg : legs )
    leg->initControllerData();

  // Phase 6: ALL legs ramp TOGETHER to a non-singular standing pose, then
  // wait with a single deadline for the whole dog.
  DOG_LOG( "---- Startup 6/6: synchronous move to stand" );
  if ( !moveAllLegsToStand() )
    return fail( "stand pose / arrival", "-" );

  for ( RobotDog_Leg* leg : legs )
    if ( !leg->motors().applyRunLimits() )
      return fail( "apply run limits", leg->name() );

#else
  // Desktop/simulation backend keeps its original initialization semantics.
  for ( RobotDog_Leg* leg : legs )
    leg->initControllerData();

  const phys::JointAngles zero_q = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 );
  for ( RobotDog_Leg* leg : legs )
  {
    if ( !leg->isActive() )
      continue;

    if ( !leg->motors().moveToJointAnglesSlowly( zero_q, 100.0f ) )
      return fail( "moveToJointAnglesSlowly( zero_q )", leg->name() );
  }
#endif

  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING && !initSimpleJump() )
    return fail( "initSimpleJump()", "-" );

  if ( moving_mode == RobotMovingMode::SLOW_SQUAT && !initSlowSquat() )
    return fail( "initSlowSquat()", "-" );

  return true;
}

#if defined(DOG_PLATFORM_STM32)
bool RobotDog::moveAllLegsToStand()
{
  struct StandTarget
  {
    phys::JointAngles start;
    phys::JointAngles end;
    bool enabled = false;
  } targets[LEGS_COUNT];

  // Same coordinates and neutral foot location already used by SIMPLE_JUMPING.
  // 151+151mm segments with hip_offset.z=-60mm -> about q1=-37deg, q2=+75deg.
  const Vector3 stand_foot = config.startup_stand_foot_m;
  const Real speed_deg_s = 40.0f;    // bound physical *actuator* speeds
  const u32 step_ms = 20;
  Real max_drive_delta_deg = 0.0f;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    targets[i].enabled = true;

    if ( !leg->motors().readJointAnglesRad( targets[i].start ) )
      return false;

    // Soft limits sit INSIDE the mechanical stops, so a leg folded against a stop at power-on is legitimately a few degrees outside them.
    // Accept the same tolerance alignZeroToJointRange() accepted while unwrapping; anything further means a broken zero.
    const Real START_TOLERANCE_RAD = DEG2RAD( 10.0f );
    LegKinematics const& kin = leg->kinematics();

    if ( kin.limits0().angleError( targets[i].start.q0 ) > START_TOLERANCE_RAD
      || kin.limits1().angleError( targets[i].start.q1 ) > START_TOLERANCE_RAD
      || kin.limits2().angleError( targets[i].start.q2 ) > START_TOLERANCE_RAD
      )
    {
      DOG_LOG_ERR( "Stand leg %s: START too far outside limits (q0=%0.1f q1=%0.1f q2=%0.1f)", leg->name(), RAD2DEG(targets[i].start.q0), RAD2DEG(targets[i].start.q1), RAD2DEG(targets[i].start.q2) );
      return false;
    }

    if ( !leg->calcJointAnglesForFootTarget( stand_foot, targets[i].end )
      || !leg->kinematics().isInsideLimits( targets[i].end ) )
      return false;

    const auto a = LegTransmission::jointToActuatorRad( targets[i].start );
    const auto b = LegTransmission::jointToActuatorRad( targets[i].end );
    max_drive_delta_deg = std::max( max_drive_delta_deg, RAD2DEG(std::fabs( b.a0 - a.a0 )) );
    max_drive_delta_deg = std::max( max_drive_delta_deg, RAD2DEG(std::fabs( b.a1 - a.a1 )) );
    max_drive_delta_deg = std::max( max_drive_delta_deg, RAD2DEG(std::fabs( b.a2 - a.a2 )) );

    DOG_LOG( "Stand leg %d: q0=%0.1f q1=%0.1f q2=%0.1f deg",
      i, RAD2DEG(targets[i].end.q0), RAD2DEG(targets[i].end.q1), RAD2DEG(targets[i].end.q2) );
  }

  // Quintic smoothstep derivative peaks at 1.875: scale time so no actual actuator exceeds the 40 deg/s commissioning ceiling.
  const Real duration_s = std::max<Real>( Real(0.4), Real(1.875) * max_drive_delta_deg / speed_deg_s );
  const int steps = std::max( 1, (int)std::ceil( duration_s * 1000.0f / step_ms ) );
  DOG_LOG( "Stand ramp: %d steps / 20ms, max drive delta %0.1f deg", steps, max_drive_delta_deg );

  for ( int n = 1; n <= steps; ++n )
  {
    const Real t = Real(n) / Real(steps);
    const Real k = t*t*t*(10.0f + t*(-15.0f + 6.0f*t));

    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      if ( !targets[i].enabled )
        continue;

      phys::JointAngles q;
      q.q0 = targets[i].start.q0 + (targets[i].end.q0 - targets[i].start.q0) * k;
      q.q1 = targets[i].start.q1 + (targets[i].end.q1 - targets[i].start.q1) * k;
      q.q2 = targets[i].start.q2 + (targets[i].end.q2 - targets[i].start.q2) * k;

      // Actuator-level command on purpose: the first steps may still be slightly outside the soft limits (see the START check above),
      // which RobotDog_Leg::setJointAnglesRad() would refuse. The end pose itself has been checked against the limits.
      RobotDog_Leg* leg = legs[i];
      if ( !leg->motors().setJointAnglesRad( q ) )
        return false;
    }

    // Abort on fault or an offline axis DURING the ramp, not only at arrival.
    for ( RobotDog_Leg* leg : legs )
    {
      if ( !leg->isActive() )
        continue;

      Gim6010* motors3[3] = { &leg->abduction(), &leg->hip(), &leg->knee() };

      for ( Gim6010* motor : motors3 )
      {
        if ( !motor->checkIsAlive( MAX_HEARTBEAT_AGE_MS ) )
          return false;

        if ( motors_snapshot[motor->motorId()].heartbeat.axis_state != (u8)Gim6010_AxisState::CLOSED_LOOP_CONTROL )
          return false;
      }
    }

    HAL_Delay( step_ms );
  }

#if 0
  // The motors moved in parallel, so waiting for them one after another costs no more than the slowest one.
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( leg->isActive() && !leg->motors().waitForTargetAngles() )
    {
      DOG_LOG_ERR( "moveAllLegsToStand: leg %s did not reach the stand pose", LEG_NAMES[i] );
      return false;
    }
  }
#else
  // Simultaneous post-move arrival check (not 12 consecutive blocking waits).
  const float MAX_ANGLE_DIFF_DEG      = 1.5f;
  const float MAX_VELOCITY_ON_FINISH  = 5.0f;

  const u32 MAX_WAIT_TIME_MS = 4000;
  const u32 t0 = HAL_GetTick();

  while ( HAL_GetTick() - t0 < MAX_WAIT_TIME_MS )
  {
    bool reached_all = true;
    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      if ( !targets[i].enabled )
        continue;

      RobotDog_Leg* leg = legs[i];

      phys::JointAngles actual;
      if ( !leg->motors().readJointAnglesRad( actual ) )
        return false;

      const phys::JointAngles& ref = targets[i].end;

      if ( std::fabs(RAD2DEG(actual.q0 - ref.q0)) > MAX_ANGLE_DIFF_DEG
        || std::fabs(RAD2DEG(actual.q1 - ref.q1)) > MAX_ANGLE_DIFF_DEG
        || std::fabs(RAD2DEG(actual.q2 - ref.q2)) > MAX_ANGLE_DIFF_DEG
        )
      {
        reached_all = false;
      }

      Gim6010* motors3[3] = { &leg->abduction(), &leg->hip(), &leg->knee() };

      for ( Gim6010* motor : motors3 )
      {
        if ( !motor->checkIsAlive( MAX_HEARTBEAT_AGE_MS ) )
          return false;

        if ( motors_snapshot[motor->motorId()].heartbeat.axis_state != (u8)Gim6010_AxisState::CLOSED_LOOP_CONTROL )
          return false;

        if ( std::fabs(motor->curVelocityDegPerSec( true )) > MAX_VELOCITY_ON_FINISH )
          reached_all = false;
      }
    }

    if ( reached_all )
      return true;

    HAL_Delay( 10 );
  }

  DOG_LOG_ERR( "Stand: one or more legs did not settle within %u ms", MAX_WAIT_TIME_MS );
#endif
  return false;
}
#endif

void RobotDog::disarmAllLegs()
{
  leg_fl.motors().disarm();
  leg_fr.motors().disarm();
  leg_rl.motors().disarm();
  leg_rr.motors().disarm();
}

double RobotDog::dtSum() const // in seconds
{
  return dt_sum_s;
}

// The controller's OWN time base: the sum of every dt it has been stepped with.
//
// It used to be dogTimeSeconds(), which on PC reads a single GLOBAL SimClock.
// That tied the gait phase to a clock nobody in this class owns, with two consequences that only matter for RL:
//   - an episode reset could not rewind the phase, so every episode started somewhere else in the step cycle for reasons invisible to the learner;
//   - several robots could not be stepped independently, which rules out parallel environments - the single biggest lever on how long a training run takes.
// 
// Accumulating dt is also strictly better on stm32: monotonic, no wraparound, no shared state.
double RobotDog::myGlobalTime() const // in seconds
{
  //return dogTimeSeconds();
  return dt_sum_s;
}

void RobotDog::reset( double start_time_s )
{
  is_faulted = false;
  dt_sum_s   = start_time_s;
  last_error[0] = '\0';

  transition.active = false;
  gait_blend_active = false;

  gait_command = GaitCommand();
  gait.reset();

  clearJointOffsets();

  // An episode starts without the feed-forward; it fades in again if the mode wants it.
  gravity_ff_level    = 0.0f;
  gravity_ff_reported = false;
  for ( RobotDog_Leg* leg : legs )
    leg->setSupportForceN( 0.0f );

  if ( moving_mode == RobotMovingMode::SIMPLE_JUMPING )
    initSimpleJump();
}

void RobotDog::setJointOffsetsRad( Real const* offsets_rad, int joints_count )
{
  DOG_ASSERT( joints_count == JOINTS_COUNT );

  if ( !offsets_rad )
{
    for ( int i = 0; i < JOINTS_COUNT; ++i )
      joint_offsets_rad[i] = 0.0f;

    has_joint_offsets = false;
    return;
  }

  for ( int i = 0; i < JOINTS_COUNT; ++i )
    joint_offsets_rad[i] = offsets_rad[i];

  has_joint_offsets = true;
}

void RobotDog::setGaitType( DogGaitType type )
{
  double time = myGlobalTime();
  gait.setGaitTypeSmooth( type, time );
}

void RobotDog::setGaitTypeHard( DogGaitType type )
{
  gait.reset( type );
}

void RobotDog::setGaitParams( GaitParams const& params )
{
  double time = myGlobalTime();
  gait.setParamsSmooth( params, time );
}

// Inverse kinematics, then the residual correction, then a clamp to the joint limits.
//
// The clamp is not optional:
// setJointAnglesRad() asserts on an out-of-limits pose and, in a release build, returns false - which the caller below turns into disarm + is_faulted.
// A policy that once asks for 0.001 rad past a limit would permanently kill the robot mid-episode.
bool RobotDog::moveFootWithOffsets( RobotDog_Leg& leg, Vector3 const& target_local_pos_m, int leg_index )
{
  if ( !leg.isActive() )
    return true;

  phys::JointAngles q;
  if ( !leg.calcJointAnglesForReachableFootTarget( target_local_pos_m, q ) )
    return false;

  Real const* off = joint_offsets_rad + leg_index * JOINTS_IN_ONE_LEG;

  q.q0 += off[0];
  q.q1 += off[1];
  q.q2 += off[2];

  leg.kinematics().clampToLimits( q );

  return leg.setJointAnglesRad( q );
}

bool RobotDog::updateController( Real dt )
{
  if ( is_faulted )
    return false;

  if ( !std::isfinite( dt ) || dt <= 0.0f )
  {
    DOG_LOG_ERR( "RobotDog::updateController(): invalid dt %0.7f", dt );
    return fail( "updateController(): invalid dt", "-" );
  }

  dt_sum_s += static_cast<double>(dt);
  double time = myGlobalTime();

  // Before the mode runs, so the targets it sends in this tick already carry the current load.
  updateGravityFeedForward( dt, time );

  GaitCommand const& cmd = gait_command;

  if ( transition.active )
  {
    if ( !updateModeTransition( time ) )
      return false; // fail() has been called
  }
  else
  switch ( moving_mode )
  {
  case RobotMovingMode::HOLD:
    break;
  case RobotMovingMode::GOAL_POINTS:
    leg_fl.processGoalPoints(); // only one leg moving
    break;
  case RobotMovingMode::SIMPLE_JUMPING:
    if ( !simple_jump_controller.updateSimpleJump( time ) )
      return fail( "jump controller", "-" );
    break;
  case RobotMovingMode::SLOW_SQUAT:
    if ( !slow_squat_controller.update( time ) )
      return fail( "slow squat", "-" );
    break;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    {
    Vector3 p_fl = gait.getFootTarget( DogLegId::FrontLeft,  time, cmd );
    Vector3 p_fr = gait.getFootTarget( DogLegId::FrontRight, time, cmd );
    Vector3 p_rl = gait.getFootTarget( DogLegId::RearLeft,   time, cmd );
    Vector3 p_rr = gait.getFootTarget( DogLegId::RearRight,  time, cmd );

    // After a runtime switch: from the stand pose into the gait, smoothly (see requestMovingMode()).
    const Real blend = gaitBlendIn( time );
    if ( blend >= 1.0f )
      gait_blend_active = false;
    else
    {
      Vector3 const& stand = config.startup_stand_foot_m;
      p_fl = stand + ( p_fl - stand ) * blend;
      p_fr = stand + ( p_fr - stand ) * blend;
      p_rl = stand + ( p_rl - stand ) * blend;
      p_rr = stand + ( p_rr - stand ) * blend;
    }

    bool commands_ok = true;

    if ( !has_joint_offsets )
    {
      // Reachable variant: a gait target beyond the leg's reach stretches the leg instead of disarming the robot.
      if ( !leg_fl.moveFootToReachable( p_fl ) ) commands_ok = false;
      if ( !leg_fr.moveFootToReachable( p_fr ) ) commands_ok = false;
      if ( !leg_rl.moveFootToReachable( p_rl ) ) commands_ok = false;
      if ( !leg_rr.moveFootToReachable( p_rr ) ) commands_ok = false;
    } else
    {
      if ( !moveFootWithOffsets( leg_fl, p_fl, 0 ) ) commands_ok = false;
      if ( !moveFootWithOffsets( leg_fr, p_fr, 1 ) ) commands_ok = false;
      if ( !moveFootWithOffsets( leg_rl, p_rl, 2 ) ) commands_ok = false;
      if ( !moveFootWithOffsets( leg_rr, p_rr, 3 ) ) commands_ok = false;
    }

    if ( !commands_ok )
      return fail( "gait command failed", "-" );
    }
    break;
  }

#if defined(DOG_PLATFORM_STM32)
  if ( moving_mode == RobotMovingMode::SLOW_SQUAT )
    sampleSquatCurrents();

  // A hold still needs fresh setpoints when axis watchdogs are enabled.
  // Gim6010::setAngleDeg() rate-limits identical frames to 150 ms.
  if ( !leg_fl.motors().keepTargetsAlive()
    || !leg_fr.motors().keepTargetsAlive()
    || !leg_rl.motors().keepTargetsAlive()
    || !leg_rr.motors().keepTargetsAlive() )
  {
    return fail( "keepalive failed", "-" );
  }
#endif

  // Steps the simulated motors; a NO-OP on stm32 - the real motors run by themselves.
  leg_fl.update( dt );
  leg_fr.update( dt );
  leg_rl.update( dt );
  leg_rr.update( dt );

  return true;
}

enum class JumpProfile
{
  SMALL_JUMP,
  AVERAGE_JUMP,
  AVERAGE2_JUMP,
  BIG_JUMP
};

// ------------------------------------------------------------------------------------------------- gravity feed-forward
//
// Without it every standing joint holds the weight on its position loop alone, i.e. through a position ERROR:
// with the joint stiffness of 8 * pos_gain * vel_gain = 41 N*m/rad the robot stood ~10 mm low and squatted 12-15 mm deeper than asked.
// Here the weight is split between the legs on the ground; each leg turns its share into the actuator torques for its commanded pose
// (tau = -J^T F, see LegKinematics::footForceToJointTorques()) and the drives receive them as the torque feed-forward of the position target.
//
// Open loop on purpose: computed from the COMMANDED poses and the gait plan - no force sensing, no feedback,
// so it cannot destabilize anything; at worst it is an offset the position loops correct.
//
// HOLD and SLOW_SQUAT: all four legs carry. The gait: only the legs in stance, each fading in after touchdown and out before lift-off.
// The jump and the goal points are dynamic or one-legged: there it fades out.
//
// With the robot in the air the same torques simply stretch the legs a little (about 1 cm at the feet, up to 2 cm in a deep squat). Expected.

// Vertical support forces, N, that hold the weight W with the centre of mass at (xc, yc), everything in the body frame, metres:
//
//     sum F = W,    sum F*x = W*xc,    sum F*y = W*yc
//
// With four feet down there are infinitely many solutions; this takes the one with the smallest sum F_i^2 / w_i, where w_i in [0, 1]
// says how much leg i is allowed to carry: F = D A^T (A D A^T + R)^-1 b, D = diag(w). A leg with w = 0 gets exactly nothing,
// a leg fading in or out gets a smoothly changing share, and the others take over the rest - in BALANCE, not in equal parts:
// with the front-left foot in the air and the CoM in the middle, the CoM lies on the FR-RL diagonal and the rear-right leg carries nothing.
//
// R makes the MOMENT balance soft (the total stays exact). It matters only when the support degenerates: at the instant one foot lands
// as another lifts (WALK1: rear-right touches down exactly when front-right lifts off) the remaining feet cannot hold the CoM, and the
// exact balance kept the full load on a leg whose w was already 0.001 - then dropped it to zero in a single 2 ms tick, a 65 N step.
// With R the share of a fading leg goes to zero together with its w, and the moment it cannot carry is left to the position loops.
// SOFT_MOMENT_M2 is in the units of sum w*x^2: well below the ~0.1 m^2 a real support has, so a proper stance is barely touched
// (2-3 N off the exact answer), and well above what a vanishing leg contributes.
//
// A trot stands on one diagonal and switches to the other at a single instant: there the load moves in one tick by design - as it does
// on the real robot at touchdown. A CoM outside the support gives negative forces: they are clipped and the rest is scaled back to W.
static void distributeWeight( Real weight_n, Real xc, Real yc, Vector3 const feet_m[LEGS_COUNT], Real const w[LEGS_COUNT], Real out_f[LEGS_COUNT] )
{
  static const double SOFT_MOMENT_M2 = 0.003;

  for ( int i = 0; i < LEGS_COUNT; ++i )
    out_f[i] = 0.0f;

  // M = A D A^T (symmetric 3x3), rows of A: [1 ...], [x - xc ...], [y - yc ...] - measured from the CoM, so b = (W, 0, 0)
  double m00 = 0, m01 = 0, m02 = 0, m11 = 0, m12 = 0, m22 = 0;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    const double wi = w[i], x = feet_m[i].x - xc, y = feet_m[i].y - yc;
    m00 += wi;      m01 += wi * x;      m02 += wi * y;
                    m11 += wi * x * x;  m12 += wi * x * y;
                                        m22 += wi * y * y;
  }

  if ( m00 <= 1e-6 || weight_n <= 0.0f )
    return; // nobody on the ground, or nothing to carry

  m00 += 1e-6 * m00;
  m11 += SOFT_MOMENT_M2;
  m22 += SOFT_MOMENT_M2;

  const double b0 = weight_n, b1 = 0.0, b2 = 0.0;

  // Cramer's rule on the symmetric 3x3
  const double c00 = m11 * m22 - m12 * m12;
  const double c01 = m02 * m12 - m01 * m22;
  const double c02 = m01 * m12 - m02 * m11;
  const double det = m00 * c00 + m01 * c01 + m02 * c02;
  if ( std::fabs( det ) < 1e-18 )
    return;

  const double c11 = m00 * m22 - m02 * m02;
  const double c12 = m01 * m02 - m00 * m12;
  const double c22 = m00 * m11 - m01 * m01;

  const double l0 = ( c00 * b0 + c01 * b1 + c02 * b2 ) / det;
  const double l1 = ( c01 * b0 + c11 * b1 + c12 * b2 ) / det;
  const double l2 = ( c02 * b0 + c12 * b1 + c22 * b2 ) / det;

  double sum = 0.0;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    double f = w[i] * ( l0 + l1 * ( feet_m[i].x - xc ) + l2 * ( feet_m[i].y - yc ) );
    if ( f < 0.0 )
      f = 0.0;
    out_f[i] = (Real)f;
    sum += f;
  }

  if ( sum > 1e-6 )
    for ( int i = 0; i < LEGS_COUNT; ++i )
      out_f[i] = (Real)( out_f[i] * ( weight_n / sum ) );
}

static Real smoothStep01( Real t )
{
  if ( t <= 0.0f ) return 0.0f;
  if ( t >= 1.0f ) return 1.0f;
  return t * t * ( 3.0f - 2.0f * t );
}

Real RobotDog::legSupportWeight( DogLegId leg_id, double time ) const
{
  if ( moving_mode != RobotMovingMode::PHASE_BASED_PARAMETRIC )
    return 1.0f;

  GaitPhaseInfo const info = gait.legPhaseInfo( leg_id, time );

  // While the gait is still being blended in from the stand (after a runtime switch), the "swinging" feet are still mostly on the ground:
  // they keep most of their share, and give it away as the blend goes on.
  const Real blend = gaitBlendIn( time );

  if ( info.is_swing )
    return 1.0f - blend;

  const Real r = config.gravity_ff_stance_ramp;
  if ( r <= 1e-3f )
    return 1.0f;

  // In after touchdown, out before lift-off, so the swing starts and ends (practically) unloaded.
  // The floor keeps a foot that IS on the ground from ever counting as absent: in a trot the old diagonal lifts off at the very tick
  // the new one lands, and with both ramps at zero nobody at all would carry the robot for that tick.
  // With the soft moment balance in distributeWeight() a leg at the floor weight carries only a few newtons.
  static const Real STANCE_MIN_WEIGHT = 1e-3f;

  const Real in  = smoothStep01( info.local_phase / r );
  const Real out = smoothStep01( ( 1.0f - info.local_phase ) / r );
  const Real w   = std::max( STANCE_MIN_WEIGHT, std::min( in, out ) );

  return 1.0f + ( w - 1.0f ) * blend;
}

void RobotDog::updateGravityFeedForward( Real dt, double time )
{
  static const Real GRAVITY_M_S2 = 9.81f;

  const bool feet_down = moving_mode == RobotMovingMode::HOLD
                      || moving_mode == RobotMovingMode::SLOW_SQUAT
                      || moving_mode == RobotMovingMode::PHASE_BASED_PARAMETRIC;

  const Real target_level = ( feet_down && config.gravity_ff_scale > 0.0f ) ? 1.0f : 0.0f;

  const Real step = ( config.gravity_ff_ramp_s > 1e-3f ) ? dt / config.gravity_ff_ramp_s : 1.0f;

  if ( gravity_ff_level < target_level )
    gravity_ff_level = std::min( target_level, gravity_ff_level + step );
  else if ( gravity_ff_level > target_level )
    gravity_ff_level = std::max( target_level, gravity_ff_level - step );

  // Where the feet are relative to the body: the commanded poses (the targets of the previous tick - 2 ms old, close enough),
  // so the split follows the gait's body sway and the squat depth.
  Vector3 feet_m [LEGS_COUNT];
  Real    weights[LEGS_COUNT];

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];

    phys::JointAngles q;
    const Vector3 foot_local = leg->motors().lastCommandedJointAnglesRad( q ) ? leg->kinematics().forward( q ) : config.startup_stand_foot_m;

    feet_m [i] = leg->legOriginBodyMm() / MILLIMETERS_IN_METER + foot_local;
    weights[i] = leg->isActive() ? legSupportWeight( static_cast<DogLegId>( i ), time ) : 0.0f;
  }

  const Real weight_n = gravity_ff_level * config.gravity_ff_scale * config.body_mass_kg * GRAVITY_M_S2;

  Real forces_n[LEGS_COUNT];
  distributeWeight( weight_n, config.com_x_mm / MILLIMETERS_IN_METER, config.com_y_mm / MILLIMETERS_IN_METER, feet_m, weights, forces_n );

  for ( int i = 0; i < LEGS_COUNT; ++i )
    legs[i]->setSupportForceN( forces_n[i] );

  if ( gravity_ff_level >= 1.0f && !gravity_ff_reported )
  {
    gravity_ff_reported = true;

    DOG_LOG( "GravityFF: %0.1f kg x %0.2f, CoM (%0.0f, %0.0f) mm, mode %s", config.body_mass_kg, config.gravity_ff_scale, config.com_x_mm, config.com_y_mm, modeName( moving_mode ) );

    for ( RobotDog_Leg* leg : legs )
    {
      LegActuatorTorques const& t = leg->feedForwardTorquesNm();
      DOG_LOG( "GravityFF: %-12s %5.1f N   abduction %+0.2f  hip %+0.2f  knee %+0.2f N*m", leg->name(), leg->supportForceN(), t.t0, t.t1, t.t2 );
    }
  }

  // Report again after the next full fade-in (a mode change that went through zero).
  if ( gravity_ff_level <= 0.0f )
    gravity_ff_reported = false;
}

// ------------------------------------------------------------------------------------------------- runtime mode switch
//
// setMovingMode() only flips the variable, and that is why the buttons "did not work":
//   SLOW_SQUAT and SIMPLE_JUMPING were never started (their controllers stayed idle, the robot just stood),
//   and the gait began from wherever its phase happened to be - every foot jumping to a target 5 cm lower and up to 15 cm away.
// requestMovingMode() does it the way init() does: first the stand pose, then the mode's own start.

static const Real   MODE_SWITCH_FOOT_SPEED_M_S = 0.05f; // the slowest part of the stand-up ramp in init() is about this fast
static const double MODE_SWITCH_MIN_S          = 0.3;
static const double MODE_SWITCH_MAX_S          = 3.0;
static const double GAIT_BLEND_IN_S            = 1.5;

bool RobotDog::requestMovingMode( RobotMovingMode mode )
{
  if ( is_faulted )
  {
    DOG_LOG_ERR( "RobotDog::requestMovingMode( %s ): refused - the robot is faulted", modeName( mode ) );
    return false;
  }

  const double time = myGlobalTime();

  // Start (or restart) from wherever the feet are commanded right now - a retarget mid-transition included.
  Real max_dist_m = 0.0f;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !commandedFootPosition( *legs[i], transition.start_foot_m[i] ) )
      transition.start_foot_m[i] = config.startup_stand_foot_m;

    const Vector3 d = config.startup_stand_foot_m - transition.start_foot_m[i];
    max_dist_m = std::max( max_dist_m, (Real)std::sqrt( d * d ) );
  }

  double duration = max_dist_m / MODE_SWITCH_FOOT_SPEED_M_S;
  duration = std::min( MODE_SWITCH_MAX_S, std::max( MODE_SWITCH_MIN_S, duration ) );

  transition.active       = true;
  transition.target       = mode;
  transition.start_time_s = time;
  transition.duration_s   = duration;

  // The mode that is being left stops right here; the robot holds while the feet travel.
  moving_mode       = RobotMovingMode::HOLD;
  gait_blend_active = false;

  DOG_LOG( "RobotDog: switching to %s - feet to the stand pose first (%0.0f mm, %0.1f s)", modeName( mode ), max_dist_m * 1000.0f, duration );
  return true;
}

bool RobotDog::updateModeTransition( double time )
{
  const double s_raw = ( time - transition.start_time_s ) / transition.duration_s;
  const Real   s     = smoothStep01( (Real)s_raw );

  Vector3 targets[LEGS_COUNT];
  for ( int i = 0; i < LEGS_COUNT; ++i )
    targets[i] = transition.start_foot_m[i] + ( config.startup_stand_foot_m - transition.start_foot_m[i] ) * s;

  if ( !moveLegsToFootTargets( targets ) )
    return fail( "mode switch: move to the stand pose", "-" );

  if ( s_raw < 1.0 )
    return true;

  transition.active = false;
  return enterMode( transition.target, time );
}

// A mode that refuses to start (the jump checks every phase is reachable BEFORE it moves anything) is not a fault:
// the robot is standing perfectly well, so it stays in HOLD and the operator sees the error. Disarming here would drop it.
bool RobotDog::enterMode( RobotMovingMode mode, double time )
{
  moving_mode = mode;

  bool started = true;

  switch ( mode )
  {
  case RobotMovingMode::SLOW_SQUAT:
    started = initSlowSquat();
    break;

  case RobotMovingMode::SIMPLE_JUMPING:
    started = initSimpleJump();
    break;

  case RobotMovingMode::PHASE_BASED_PARAMETRIC:
    gait.reset();
    gait_blend_active  = true;
    gait_blend_start_s = time;
    break;

  case RobotMovingMode::HOLD:
  case RobotMovingMode::GOAL_POINTS:
  default:
    break;
  }

  if ( !started )
  {
    DOG_LOG_ERR( "RobotDog: %s could not start - staying in Hold", modeName( mode ) );
    moving_mode = RobotMovingMode::HOLD;
    return true;
  }

  DOG_LOG( "RobotDog: mode %s", modeName( mode ) );
  return true;
}

Real RobotDog::gaitBlendIn( double time ) const
{
  if ( !gait_blend_active )
    return 1.0f;

  return smoothStep01( (Real)( ( time - gait_blend_start_s ) / GAIT_BLEND_IN_S ) );
}

bool RobotDog::commandedFootPosition( RobotDog_Leg& leg, Vector3& out_local_m )
{
  phys::JointAngles q;
  if ( !leg.motors().lastCommandedJointAnglesRad( q ) )
    return false;

  out_local_m = leg.kinematics().forward( q );
  return true;
}

bool RobotDog::moveLegsToFootTargets( Vector3 const targets_m[LEGS_COUNT] )
{
  // Same rule as moveAllActiveLegsTo(): every IK first, so a leg that cannot reach leaves ALL legs where they are.
  phys::JointAngles q[LEGS_COUNT];

  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( legs[i]->isActive() && !legs[i]->calcJointAnglesForFootTarget( targets_m[i], q[i] ) )
      return false;

  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( legs[i]->isActive() && !legs[i]->setJointAnglesRad( q[i] ) )
      return false;

  return true;
}

bool RobotDog::initSimpleJump()
{
  DOG_LOG( "RobotDog::initSimpleJump()" );

  SimpleJumpParams jump;
  jump.stand_pos = config.startup_stand_foot_m;

  JumpProfile jump_profile = JumpProfile::SMALL_JUMP;
  //JumpProfile jump_profile = JumpProfile::AVERAGE_JUMP;
  //JumpProfile jump_profile = JumpProfile::AVERAGE2_JUMP;
  //JumpProfile jump_profile = JumpProfile::BIG_JUMP;

  switch ( jump_profile )
  {
  case JumpProfile::SMALL_JUMP:
    // From the -300 mm stand, a crouch of dz pulls the foot up to z = -300 + dz; the thigh then leans acos((|z| - 60) / 302).
    // 95 mm needs 61 deg - past the 60 deg backward limit of the FRONT hips. 80 mm needs 58 deg.
    // The other profiles below still crouch 95 mm: startSimpleJump() refuses them until they are retuned.
    jump.crouch     .set(  0.080f, 500 ); // was 0.095f
    jump.push       .set( -0.050f, 405 );
    jump.tuck       .set(  0.070f, 220 );
    jump.before_land.set(  0.020f, 300 );
    jump.land       .set(  0.000f, 100 );
    jump.recover    .set(  0.000f, 100 );
    break;

  case JumpProfile::AVERAGE_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 300 );
    jump.tuck       .set(  0.080f,  80 );
    jump.before_land.set( -0.020f,  80 );
    jump.land       .set(  0.070f, 150 );
    jump.recover    .set(  0.000f, 700 );
    break;

  case JumpProfile::AVERAGE2_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 200 );
    jump.tuck       .set(  0.080f,  80 );
    jump.before_land.set( -0.020f, 110 );
    jump.land       .set(  0.070f, 200 );
    jump.recover    .set(  0.000f, 700 );
    break;

  case JumpProfile::BIG_JUMP:
    jump.crouch     .set(  0.095f, 500 );
    jump.push       .set( -0.050f, 150 );
    jump.tuck       .set(  0.096f, 100 );
    jump.before_land.set( -0.020f, 140 );
    jump.land       .set(  0.070f, 300 );
    jump.recover    .set(  0.000f, 700 );
    break;
  }

  jump.prepare_timeout_ms = 4000;
  jump.arrival_timeout_ms = 1600;
  jump.target_tolerance_m = 0.006f;

  double time = myGlobalTime();

  if ( !simple_jump_controller.startSimpleJump( jump, time ) )
  {
    DOG_LOG_ERR( "startSimpleJump() FAILED" );
    return false;
  }

  return true;
}

// Depth sets the load. With the foot under the hip BOTH the hip and the knee motor carry about F * 151 mm * sin(thigh lean),
// and the lean grows as the feet come up. At ~50 N per leg, starting from the -300 mm stand (4.6 N*m per motor already):
//
//   depth    feet at    thigh lean    torque per motor at the bottom
//   40 mm    -260 mm    48.5 deg      ~5.7 N*m
//   60 mm    -240 mm    53.4 deg      ~6.1 N*m
//   80 mm    -220 mm    58.0 deg      ~6.4 N*m   (the front hips allow 60 deg back)
//
// At the 10 A run limit a standard GIM6010-8 (~0.61 N*m/A at the output) tops out at ~6 N*m, so from about 60 mm on
// those joints are expected to sag - the high-torque drives (~1.25 N*m/A) have twice that. Start shallow, then go deeper.
bool RobotDog::initSlowSquat()
{
  SlowSquatParams squat;
  squat.stand_pos = config.startup_stand_foot_m; // init() left the robot standing exactly here: the first command does not jump
  squat.depth_m   = 0.040f;
  squat.period_s  = 7.0f;
  squat.cycles    = 20;

  return slow_squat_controller.startSquat( squat, myGlobalTime() );
}

#if defined(DOG_PLATFORM_STM32)
// At the deepest point of every squat the joints carry the most. Ask every drive for its measured Iq there
// (remote frames: 3 per leg, 6 per bus, once per cycle) and log the answers a few milliseconds later.
void RobotDog::sampleSquatCurrents()
{
  const u32 now = HAL_GetTick();

  if ( slow_squat_controller.takeBottomEvent() )
  {
    for ( RobotDog_Leg* leg : legs )
    {
      if ( !leg->isActive() )
        continue;

      leg->abduction().requestIq();
      leg->hip      ().requestIq();
      leg->knee     ().requestIq();
    }

    squat_iq_request_ms = now;
    squat_iq_pending    = true;
    return;
  }

  const u32 ANSWER_WAIT_MS = 20;
  if ( !squat_iq_pending || now - squat_iq_request_ms < ANSWER_WAIT_MS )
    return;

  squat_iq_pending = false;
  takeAllMotorsSnapshot();

  // An answer older than the request is a MISSING answer (printed as nan), not a zero current.
  auto iq = [this]( Gim6010& motor ) -> float
  {
    IqState const& s = motors_snapshot[motor.motorId()].iq;
    const bool fresh = s.last_t != 0 && (u32)( s.last_t - squat_iq_request_ms ) < 0x80000000u;
    return fresh ? s.measured : NAN;
  };

  float a[LEGS_COUNT][3];
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    const bool on = leg->isActive();
    a[i][0] = on ? iq( leg->abduction() ) : NAN;
    a[i][1] = on ? iq( leg->hip()       ) : NAN;
    a[i][2] = on ? iq( leg->knee()      ) : NAN;
  }

  DOG_LOG( "SlowSquat bottom Iq, A (abd hip knee)   %s %+0.1f %+0.1f %+0.1f   %s %+0.1f %+0.1f %+0.1f   %s %+0.1f %+0.1f %+0.1f   %s %+0.1f %+0.1f %+0.1f",
           legs[0]->name(), a[0][0], a[0][1], a[0][2],
           legs[1]->name(), a[1][0], a[1][1], a[1][2],
           legs[2]->name(), a[2][0], a[2][1], a[2][2],
           legs[3]->name(), a[3][0], a[3][1], a[3][2] );
}
#endif
