#include "simple_jump.h"
#include "dog_platform.h"
#include <zygo/math/common/scalar.h>


SimpleJumpPhaseParams::SimpleJumpPhaseParams( SimpleJumpPhase phase_type, Real dz_m, u32 duration_ms, bool use_fast_curve, bool wait_legs_after_phase )
  : phase_type  ( phase_type )
  , dz_m        ( dz_m )
  , duration_ms ( duration_ms )

  , use_fast_curve        ( use_fast_curve )
  , wait_legs_after_phase ( wait_legs_after_phase )
{
}

void SimpleJumpPhaseParams::set( Real dz_m, u32 duration_ms )
{
  this->dz_m        = dz_m;
  this->duration_ms = duration_ms;
}


SimpleJumpParams::SimpleJumpParams()
  : stand_pos            ( 0.0f, 0.0f, 0.0f )

  // Just default params!
  // use RobotDog::initSimpleJump()
  , crouch          ( SimpleJumpPhase::CROUCH     ,  0.055f, 450 )
  , push            ( SimpleJumpPhase::PUSH       , -0.055f, 220, true, false )
  , tuck            ( SimpleJumpPhase::TUCK       ,  0.065f, 220, false, false )
  , before_land     ( SimpleJumpPhase::BEFORE_LAND, -0.020f,  30, false, false )
  , land            ( SimpleJumpPhase::LAND       ,  0.020f, 180 )
  , recover         ( SimpleJumpPhase::RECOVER    ,  0.000f, 450 )

  , prepare_timeout_ms   ( 4000 )
  , arrival_timeout_ms   ( 1600 )
  , target_tolerance_m   ( 0.006f )
{
}

SimpleJumpController::SimpleJumpController(
    RobotDog_Leg& leg_fl
  , RobotDog_Leg& leg_fr
  , RobotDog_Leg& leg_rl
  , RobotDog_Leg& leg_rr
)
  : legs { &leg_fl, &leg_fr, &leg_rl, &leg_rr }
{
}

int SimpleJumpController::activeLegsCount() const
{
  int count = 0;

  for ( RobotDog_Leg const* leg : legs )
    if ( leg->isActive() )
      ++count;

  return count;
}

bool SimpleJumpController::moveAllActiveLegsTo( Vector3 const& target )
{
  std::array<phys::JointAngles, LEGS_COUNT> joint_targets;
  std::array<bool, LEGS_COUNT> active = {};

  bool has_active_legs = false;

  // First calculate every target. If one active leg has stale feedback or
  // no IK solution, do not send a new command to only part of the robot.
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    active[i] = true;
    has_active_legs = true;

    if ( !leg->calcJointAnglesForFootTarget( target, joint_targets[i] ) )
      return false;
  }

  if ( !has_active_legs )
    return false;

  // Only after all calculations succeeded do we commit the commands.
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( active[i] )
    {
      if ( !legs[i]->setJointAnglesRad( joint_targets[i] ) )
      {
      	DOG_LOG_ERR( "setJointAnglesRad() for leg %d FAILED", i );
        return false;
      }
    }

  return true;
}

bool SimpleJumpController::allActiveLegsReached( Vector3 const& target, Real& max_distance_m, int& feedback_errors )
{
  bool has_active_legs = false;
  bool all_reached = true;

  max_distance_m = 0.0f;
  feedback_errors = 0;

  for ( RobotDog_Leg* leg : legs )
{
    if ( !leg->isActive() )
      continue;

    has_active_legs = true;

    Vector3 current_pos;
    if ( !leg->readFootPosition( current_pos ) )
{
      ++feedback_errors;
      all_reached = false;
      continue;
}

    Real distance = current_pos.distTo( target );
    if ( distance > max_distance_m )
      max_distance_m = distance;

    if ( distance > simple_jump_params.target_tolerance_m )
      all_reached = false;
}

  return has_active_legs && all_reached;
}

bool SimpleJumpController::startSimpleJump( SimpleJumpParams const& params, double time )
{
  if ( isSimpleJumpActive() )
  {
    DOG_LOG_ERR( "startSimpleJump()  a jump is already active" );
    return false;
  }

  if ( activeLegsCount() == 0 )
  {
    DOG_LOG_ERR( "startSimpleJump()  there are no active legs" );
    simple_jump_phase = SimpleJumpPhase::FAILED;
    return false;
  }

  if ( !checkPhaseTargetsReachable( params ) )
  {
    simple_jump_phase = SimpleJumpPhase::FAILED;
    return false;
  }

  simple_jump_params = params;

  DOG_LOG(
    "startSimpleJump()  active legs %d, stand_pos (%0.1f, %0.1f, %0.1f) mm",
    activeLegsCount(),
    params.stand_pos.x * 1000.0f,
    params.stand_pos.y * 1000.0f,
    params.stand_pos.z * 1000.0f
  );

  const u32 now_ms = static_cast<u32>( time * 1000.0 );

  simple_jump_current_pos    = params.stand_pos;
  simple_jump_segment_start  = params.stand_pos;
  simple_jump_segment_target = params.stand_pos;

  // PREPARE is intentionally not a blocking wait. It will retry the first
  // command from updateSimpleJump(), which is important on stm32: directly
  // after init() the first fresh encoder snapshot may not have arrived yet.
  startPrepare( now_ms );
  return true;
}

// Refuses a jump whose phase targets some active leg cannot reach on its own knee branch inside its joint limits -
// BEFORE anything moves, instead of failing (and disarming) in the middle of a crouch.
// With the foot under the hip every phase target lies on one vertical line, along which the joint angles change monotonically,
// so the phase endpoints cover the whole trajectory between them.
bool SimpleJumpController::checkPhaseTargetsReachable( SimpleJumpParams const& params ) const
{
  SimpleJumpPhaseParams const* const phases[] =
  {
    &params.crouch, &params.push, &params.tuck, &params.before_land, &params.land, &params.recover
  };

  const phys::JointAngles seed = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 ); // the knee branch is fixed by the kinematics config anyway

  for ( RobotDog_Leg const* leg : legs )
  {
    if ( !leg->isActive() )
      continue;

    for ( SimpleJumpPhaseParams const* phase : phases )
    {
      Vector3 target = params.stand_pos;
      target.z += phase->dz_m;

      phys::JointAngles q;
      if ( !leg->kinematics().inverse( target, seed, q ) )
      {
        DOG_LOG_ERR( "startSimpleJump()  leg %s: phase %d target (%0.1f, %0.1f, %0.1f) mm is out of reach on its knee branch within the joint limits",
                     leg->name(), static_cast<int>( phase->phase_type ), target.x * 1000.0f, target.y * 1000.0f, target.z * 1000.0f );
        return false;
      }
    }
  }

  return true;
}

Real SimpleJumpController::simpleJumpSmoothStep( Real t )
{
  to01range( t );

  Real t3 = t * t * t;

  // Quintic smoothstep: speed and acceleration are zero at both ends.
  return
      10.0f * t3
    - 15.0f * t3 * t
    +  6.0f * t3 * t * t;
}

Real SimpleJumpController::simpleJumpFastCurve( Real t )
{
  to01range( t );

  // Accelerating takeoff curve: zero target velocity at the beginning and maximum extension velocity at the end of the segment.
  return t * t;
}


void SimpleJumpController::startPrepare( u32 now_ms )
{
  simple_jump_phase          = SimpleJumpPhase::PREPARE;
  simple_jump_stage          = SimpleJumpStage::MOVING;
  simple_jump_phase_start_ms = now_ms;
  simple_jump_wait_start_ms  = now_ms;
}

void SimpleJumpController::startSimpleJumpPhase(
  SimpleJumpPhase phase,
  Vector3 const& target,
  u32 now_ms
)
{
  simple_jump_phase           = phase;
  simple_jump_stage          = SimpleJumpStage::MOVING;
  simple_jump_phase_start_ms  = now_ms;

  simple_jump_segment_start   = simple_jump_current_pos;
  simple_jump_segment_target  = target;
}

void SimpleJumpController::startWaitingForLegs( u32 now_ms )
{
  simple_jump_stage         = SimpleJumpStage::WAITING_FOR_LEGS;
  simple_jump_wait_start_ms = now_ms;
}

bool SimpleJumpController::updateWaitingForLegs(
  u32 now_ms,
  u32 timeout_start_ms,
  u32 timeout_ms,
  SimpleJumpPhase next_phase,
  Vector3 const& next_target
)
{
  Real max_distance_m = 0.0f;
  int feedback_errors = 0;

  if ( allActiveLegsReached( simple_jump_segment_target, max_distance_m, feedback_errors ) )
  {
    simple_jump_current_pos = simple_jump_segment_target;
    startSimpleJumpPhase( next_phase, next_target, now_ms );
    return true;
  }

  if ( now_ms - timeout_start_ms >= timeout_ms )
  {
    DOG_LOG_ERR(
      "SimpleJump timeout: phase %d, max foot error %.1f mm, feedback errors %d",
      static_cast<int>( simple_jump_phase ),
      max_distance_m * 1000.0f,
      feedback_errors
    );

    return fail( "not all active legs reached the phase target" );
  }

  return true;
}


bool SimpleJumpController::updatePrepare(
  u32 now_ms,
  Vector3 const& crouch_pos
)
{
  if ( simple_jump_stage == SimpleJumpStage::MOVING )
  {
    if ( moveAllActiveLegsTo( simple_jump_params.stand_pos ) )
    {
      startWaitingForLegs( now_ms );
      return true;
    }

    // A missing first encoder frame is not a fatal error. Keep the regular
    // controller loop alive and retry until the prepare timeout expires.
    if ( now_ms - simple_jump_phase_start_ms >= simple_jump_params.prepare_timeout_ms )
      return fail( "could not command stand_pos during PREPARE" );

    return true;
  }

  return updateWaitingForLegs(
    now_ms,
    simple_jump_phase_start_ms,
    simple_jump_params.prepare_timeout_ms,
    SimpleJumpPhase::CROUCH,
    crouch_pos
  );
}


bool SimpleJumpController::updateSimpleJumpSegment(
  u32 now_ms,
  SimpleJumpPhaseParams const& cur_phase,
  SimpleJumpPhaseParams const& next_phase,
  Vector3 const& next_target
)
{
  if ( simple_jump_stage == SimpleJumpStage::WAITING_FOR_LEGS )
  {
    return updateWaitingForLegs(
      now_ms,
      simple_jump_wait_start_ms,
      simple_jump_params.arrival_timeout_ms,
      next_phase.phase_type,
      next_target
    );
  }

  // This subtraction remains correct across u32 overflow.
  const u32 elapsed_ms = now_ms - simple_jump_phase_start_ms;

  Real t = (cur_phase.duration_ms == 0)
    ? REAL_ONE
    : static_cast<Real>( elapsed_ms ) / static_cast<Real>( cur_phase.duration_ms );

  to01range( t );

  Real trajectory_t = cur_phase.use_fast_curve
      ? simpleJumpFastCurve ( t )
      : simpleJumpSmoothStep( t );

  simple_jump_current_pos = Vector3::lerpVectors(
    simple_jump_segment_start,
    simple_jump_segment_target,
    trajectory_t
  );

  if ( !moveAllActiveLegsTo( simple_jump_current_pos ) )
    return fail( "could not command every active leg" );

  if ( ge( t, REAL_ONE ) )
  {
    // Send the exact endpoint once. Some phases then wait for the real/simulated
    // legs to catch up; dynamic phases such as PUSH continue immediately.
    simple_jump_current_pos = simple_jump_segment_target;

    if ( !moveAllActiveLegsTo( simple_jump_segment_target ) )
      return fail( "could not command the exact phase endpoint" );

    if ( cur_phase.wait_legs_after_phase )
    startWaitingForLegs( now_ms );
    else
      startSimpleJumpPhase( next_phase.phase_type, next_target, now_ms );
  }

  return true;
}


bool SimpleJumpController::updateSimpleJump( double time )
{
  const u32 now_ms = static_cast<u32>( time * 1000.0 );

  Vector3 const stand_pos = simple_jump_params.stand_pos;
  Vector3 next_phase_pos = stand_pos;

  SimpleJumpPhaseParams const* cur_phase  = nullptr;
  SimpleJumpPhaseParams const* next_phase = nullptr;

  switch ( simple_jump_phase )
  {
    case SimpleJumpPhase::IDLE:
      return true;

    case SimpleJumpPhase::FAILED:
      return false;

    case SimpleJumpPhase::PREPARE:
      next_phase = &simple_jump_params.crouch;
      next_phase_pos.z += next_phase->dz_m;
      return updatePrepare( now_ms, next_phase_pos );

    case SimpleJumpPhase::CROUCH:
      cur_phase  = &simple_jump_params.crouch;
      next_phase = &simple_jump_params.push;
      break;

    case SimpleJumpPhase::PUSH:
      cur_phase  = &simple_jump_params.push;
      next_phase = &simple_jump_params.tuck;
      break;

    case SimpleJumpPhase::TUCK:
      cur_phase  = &simple_jump_params.tuck;
      next_phase = &simple_jump_params.before_land;
      break;

    case SimpleJumpPhase::BEFORE_LAND:
      cur_phase  = &simple_jump_params.before_land;
      next_phase = &simple_jump_params.land;
      break;

    case SimpleJumpPhase::LAND:
      cur_phase  = &simple_jump_params.land;
      next_phase = &simple_jump_params.recover;
      break;

    case SimpleJumpPhase::RECOVER:
      cur_phase  = &simple_jump_params.recover;
      next_phase = &simple_jump_params.crouch;
      break;
  }

  if ( cur_phase )
  {
    next_phase_pos.z += next_phase->dz_m;
    return updateSimpleJumpSegment(
      now_ms,
      *cur_phase,
      *next_phase,
      next_phase_pos
    );
  }

  return fail( "unknown jump phase" );
}


bool SimpleJumpController::fail( char const* reason )
{
  DOG_LOG_ERR( "SimpleJump FAILED: %s", reason );
  simple_jump_phase = SimpleJumpPhase::FAILED;
  return false;
}


void SimpleJumpController::abortSimpleJump()
{
  // Keep holding the last target already stored in the motor controllers.
  simple_jump_phase = SimpleJumpPhase::IDLE;
  simple_jump_stage = SimpleJumpStage::MOVING;
}


bool SimpleJumpController::isSimpleJumpActive() const
{
  return simple_jump_phase != SimpleJumpPhase::IDLE
      && simple_jump_phase != SimpleJumpPhase::FAILED;
}
