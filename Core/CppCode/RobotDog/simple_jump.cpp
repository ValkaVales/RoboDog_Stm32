#include "simple_jump.h"
#include "dog_platform.h"
#include <zygo/math/common/scalar.h>


SimpleJumpParams::SimpleJumpParams()
  : stand_pos            ( 0.0f, 0.0f, 0.0f )
  , crouch_dz_m          (  0.010f )
  , push_dz_m            ( -0.015f )
  , tuck_dz_m            (  0.010f )
  , land_dz_m            ( -0.003f )
  , crouch_duration_ms   ( 600 )
  , push_duration_ms     ( 300 )
  , tuck_duration_ms     ( 200 )
  , land_duration_ms     ( 350 )
  , recover_duration_ms  ( 600 )
{
}


SimpleJumpController::SimpleJumpController( RobotDog_Leg& leg )
  : leg ( leg )
{
}

bool SimpleJumpController::startSimpleJump( SimpleJumpParams const& params, double time )
{
  // We do not launch next jump while the previous one is still in progress.
  if ( isSimpleJumpActive() )
  {
    DOG_LOG_ERR( "startSimpleJump()  a jump is already active" );
    return false;
  }

  DOG_LOG( "startSimpleJump()   params.stand_pos (%0.1f, %0.1f, %0.1f)", params.stand_pos.x * 1000.0f, params.stand_pos.y * 1000.0f, params.stand_pos.z * 1000.0f );
  simple_jump_params = params;

  // We assume that before launch the leg is already near stand_pos.
  simple_jump_current_pos     = params.stand_pos;
  simple_jump_segment_start   = params.stand_pos;
  simple_jump_segment_target  = params.stand_pos;

  // First, we send the normal stance point.
  // If it's not accessible to IK, we don't trigger the jump.
  if ( !leg.moveFootTo( params.stand_pos ) )
  {
    DOG_LOG_ERR( "startSimpleJump()  stand_pos is unreachable" );
    simple_jump_phase = SimpleJumpPhase::FAILED;
    return false;
  }

  leg.waitForAllMotorsTargetAngle(); // blocking on stm32; returns immediately in the sim

  Vector3 crouch_pos = params.stand_pos;
  crouch_pos.z += params.crouch_dz_m;

  // Check that the crouch point is also accessible.
  //
  // Important: moveFootTo() would already send a command to the motor here, so we don't call it separately now.
  // The accessibility of the point will be checked during the first updateSimpleJump().
  u32 now_ms = (u32)(time * 1000);
  startSimpleJumpPhase( SimpleJumpPhase::CROUCH, crouch_pos, now_ms );
  return true;
}

Real SimpleJumpController::simpleJumpSmoothStep( Real t )
{
  to01range( t );

  Real t3 = t * t * t;

  // Quintic smoothstep: speed and acceleration are zero at the beginning and end of the movement
  return
      10.0f * t3
    - 15.0f * t3 * t
    +  6.0f * t3 * t * t;
}


Real SimpleJumpController::simpleJumpFastCurve( Real t )
{
  to01range( t );

  // Sharper acceleration during the push.
  // The target moves slowly at first, then the speed increases rapidly.
  return t * t;
}


void SimpleJumpController::startSimpleJumpPhase( SimpleJumpPhase phase, Vector3 const& target, u32 now_ms )
{
  simple_jump_phase           = phase;
  simple_jump_phase_start_ms  = now_ms;
  simple_jump_segment_start   = simple_jump_current_pos;
  simple_jump_segment_target  = target;
}


bool SimpleJumpController::updateSimpleJumpSegment(
  u32 now_ms,
  u32 duration_ms,
  SimpleJumpPhase next_phase,
  Vector3 const& next_target,
  bool use_fast_curve
)
{
  // This subtraction works correctly even if u32 overflows
  u32 elapsed_ms = now_ms - simple_jump_phase_start_ms;

  Real t = (duration_ms == 0)
    ? 1.0f
    : (Real)elapsed_ms / (Real)duration_ms;

  to01range( t );

  Real trajectory_t =
    use_fast_curve
      ? simpleJumpFastCurve ( t )
      : simpleJumpSmoothStep( t );

  simple_jump_current_pos = Vector3::lerpVectors( simple_jump_segment_start, simple_jump_segment_target, trajectory_t );

  if ( !leg.moveFootTo( simple_jump_current_pos ) )
  {
    simple_jump_phase = SimpleJumpPhase::FAILED;
    return false;
  }

  if ( ge( t, REAL_ONE ) )
  {
    // Before switching the phase, we maintain the exact final position.
    simple_jump_current_pos = simple_jump_segment_target;
    startSimpleJumpPhase( next_phase, next_target, now_ms );
  }

  return true;
}


bool SimpleJumpController::updateSimpleJump( double time )
{
  //if ( isSimpleJumpActive() )
  //  DOG_LOG( "updateSimpleJump()  phase %d", simple_jump_phase );

  //u32 now_ms = HAL_GetTick();
  u32 now_ms = (u32)(time * 1000);

  Vector3 stand_pos = simple_jump_params.stand_pos;

  Vector3 crouch_pos = stand_pos;
  crouch_pos.z += simple_jump_params.crouch_dz_m;

  Vector3 push_pos = stand_pos;
  push_pos.z += simple_jump_params.push_dz_m;

  Vector3 tuck_pos = stand_pos;
  tuck_pos.z += simple_jump_params.tuck_dz_m;

  Vector3 land_pos = stand_pos;
  land_pos.z += simple_jump_params.land_dz_m;

  switch ( simple_jump_phase )
  {
    case SimpleJumpPhase::IDLE  : return true;
    case SimpleJumpPhase::FAILED: return false;

    case SimpleJumpPhase::CROUCH: return updateSimpleJumpSegment( now_ms, simple_jump_params.crouch_duration_ms, SimpleJumpPhase::PUSH   , push_pos  , false );
    case SimpleJumpPhase::PUSH  : return updateSimpleJumpSegment( now_ms, simple_jump_params.push_duration_ms  , SimpleJumpPhase::TUCK   , tuck_pos  , true  );
    case SimpleJumpPhase::TUCK  : return updateSimpleJumpSegment( now_ms, simple_jump_params.tuck_duration_ms  , SimpleJumpPhase::LAND   , land_pos  , false );
    case SimpleJumpPhase::LAND  : return updateSimpleJumpSegment( now_ms, simple_jump_params.land_duration_ms  , SimpleJumpPhase::RECOVER, stand_pos , false );

    case SimpleJumpPhase::RECOVER:
    {
      u32 elapsed_ms = now_ms - simple_jump_phase_start_ms;

      Real t = (simple_jump_params.recover_duration_ms == 0)
        ? 1.0f
        : (Real)elapsed_ms / (Real)simple_jump_params.recover_duration_ms;

      to01range( t );

      simple_jump_current_pos = Vector3::lerpVectors( simple_jump_segment_start, simple_jump_segment_target, simpleJumpSmoothStep(t) );

      if ( !leg.moveFootTo( simple_jump_current_pos ) )
      {
        simple_jump_phase = SimpleJumpPhase::FAILED;
        return false;
      }

      if ( ge( t, REAL_ONE ) )
      {
        simple_jump_current_pos = stand_pos;
        simple_jump_phase = SimpleJumpPhase::CROUCH;//IDLE;
      }

      return true;
    }
  }

  simple_jump_phase = SimpleJumpPhase::FAILED;
  return false;
}


void SimpleJumpController::abortSimpleJump()
{
  // We don't send a new point abruptly.
  // We simply terminate the automaton and continue holding the last sent position.
  simple_jump_phase = SimpleJumpPhase::IDLE;
}


bool SimpleJumpController::isSimpleJumpActive() const
{
  return simple_jump_phase != SimpleJumpPhase::IDLE
      && simple_jump_phase != SimpleJumpPhase::FAILED;
}


