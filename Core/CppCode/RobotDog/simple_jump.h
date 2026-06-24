#pragma once

#include <MyMath/Vector/vector3f.h>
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
  Vector3f stand_pos;

  // All offsets are measured from stand_pos.
  //
  // For a coordinate system where -Z points downwards:
  //
  // crouch_dz > 0 — shorten the leg;
  // push_dz   < 0 — extend the leg;
  // tuck_dz   > 0 — tuck the leg;
  // land_dz is usually around 0 or slightly less than 0.
  float crouch_dz_m;
  float push_dz_m;
  float tuck_dz_m;
  float land_dz_m;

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

  Vector3f simple_jump_current_pos;
  Vector3f simple_jump_segment_start;
  Vector3f simple_jump_segment_target;

public:
  SimpleJumpController( RobotDog_Leg& leg );

  bool startSimpleJump( SimpleJumpParams const& params );

  bool updateSimpleJump();
  void abortSimpleJump();

  bool isSimpleJumpActive() const;
  inline  SimpleJumpPhase getSimpleJumpPhase() const { return simple_jump_phase; }

private:
  void startSimpleJumpPhase( SimpleJumpPhase phase, Vector3f const& target, u32 now_ms );

  bool updateSimpleJumpSegment(
    u32 now_ms,
    u32 duration_ms,
    SimpleJumpPhase next_phase,
    Vector3f const& next_target,
    bool use_fast_curve
  );

  static float simpleJumpSmoothStep ( float t );
  static float simpleJumpFastCurve  ( float t );
};

