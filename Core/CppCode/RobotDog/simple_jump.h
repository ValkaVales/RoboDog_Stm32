#pragma once

#include <zygo/math/vector/vec3.h>
#include "robot_dog_leg.h"


enum class SimpleJumpPhase : u8
{
  IDLE,
  CROUCH,
  PUSH,
  TUCK,
  LAND,
  RECOVER,
  FAILED
};

struct SimpleJumpParams
{
  // Normal foot standing point
  Vector3 stand_pos;

  // All offsets are measured from stand_pos.
  //
  // For a coordinate system where -Z points downwards:
  //
  // crouch_dz > 0 — shorten the leg;
  // push_dz   < 0 — extend the leg;
  // tuck_dz   > 0 — tuck the leg;
  // land_dz is usually around 0 or slightly less than 0.
  Real crouch_dz_m;
  Real push_dz_m;
  Real tuck_dz_m;
  Real land_dz_m;

  u32 crouch_duration_ms;
  u32 push_duration_ms;
  u32 tuck_duration_ms;
  u32 land_duration_ms;
  u32 recover_duration_ms;

  SimpleJumpParams();
};

class SimpleJumpController
{
private:
  RobotDog_Leg& leg;

  SimpleJumpParams simple_jump_params;

  SimpleJumpPhase simple_jump_phase = SimpleJumpPhase::IDLE;
  u32 simple_jump_phase_start_ms = 0;

  Vector3 simple_jump_current_pos;
  Vector3 simple_jump_segment_start;
  Vector3 simple_jump_segment_target;

public:
  SimpleJumpController( RobotDog_Leg& leg );

  bool startSimpleJump( SimpleJumpParams const& params, double time );

  bool updateSimpleJump( double time );
  void abortSimpleJump();

  bool isSimpleJumpActive() const;
  inline  SimpleJumpPhase getSimpleJumpPhase() const { return simple_jump_phase; }

private:
  void startSimpleJumpPhase( SimpleJumpPhase phase, Vector3 const& target, u32 now_ms );

  bool updateSimpleJumpSegment(
    u32 now_ms,
    u32 duration_ms,
    SimpleJumpPhase next_phase,
    Vector3 const& next_target,
    bool use_fast_curve
  );

  static Real simpleJumpSmoothStep ( Real t );
  static Real simpleJumpFastCurve  ( Real t );
};

