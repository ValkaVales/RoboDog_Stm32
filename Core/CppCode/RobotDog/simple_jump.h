#pragma once

#include <array>
#include <zygo/math/vector/vec3.h>
#include "robot_dog_leg.h"
#include "dog_consts.h"


enum class SimpleJumpPhase : u8
{
  IDLE,

  // Move all active legs to the normal standing point before starting.
  PREPARE,

  CROUCH,
  PUSH,
  TUCK,
  BEFORE_LAND,
  LAND,
  RECOVER,

  FAILED
};


enum class SimpleJumpStage : u8
{
  MOVING,
  WAITING_FOR_LEGS
};

struct SimpleJumpPhaseParams
{
  SimpleJumpPhase phase_type;
  Real dz_m;   // all offsets are measured from stand_pos
  u32 duration_ms;

  bool use_fast_curve;
  bool wait_legs_after_phase;

  SimpleJumpPhaseParams( SimpleJumpPhase phase_type, Real dz_m, u32 duration_ms, bool use_fast_curve = false, bool wait_legs_after_phase = true );
  void set( Real dz_m, u32 duration_ms );
};

struct SimpleJumpParams
{
  // Normal foot standing point in the local coordinates of every leg.
  Vector3 stand_pos;

  SimpleJumpPhaseParams crouch;       // shorten the leg
  SimpleJumpPhaseParams push;         // extend the leg
  SimpleJumpPhaseParams tuck;         // tuck the leg
  SimpleJumpPhaseParams before_land;  // extend the leg slightly for landing
  SimpleJumpPhaseParams land;         // tuck the leg again while landing
  SimpleJumpPhaseParams recover;

  // Maximum time to reach stand_pos before the first jump.
  u32 prepare_timeout_ms;

  // Maximum additional waiting time after any trajectory has finished.
  u32 arrival_timeout_ms;

  // A leg is considered to have reached the target when the current foot
  // position is no farther than this distance from it.
  Real target_tolerance_m;

  SimpleJumpParams();
};


class SimpleJumpController
{
private:
  std::array<RobotDog_Leg*, LEGS_COUNT> legs;

  SimpleJumpParams simple_jump_params;

  SimpleJumpPhase simple_jump_phase = SimpleJumpPhase::IDLE;
  SimpleJumpStage simple_jump_stage = SimpleJumpStage::MOVING;

  u32 simple_jump_phase_start_ms = 0;
  u32 simple_jump_wait_start_ms  = 0;

  Vector3 simple_jump_current_pos;
  Vector3 simple_jump_segment_start;
  Vector3 simple_jump_segment_target;

public:
  SimpleJumpController(
      RobotDog_Leg& leg_fl
    , RobotDog_Leg& leg_fr
    , RobotDog_Leg& leg_rl
    , RobotDog_Leg& leg_rr
  );

  bool startSimpleJump( SimpleJumpParams const& params, double time );

  bool updateSimpleJump( double time );
  void abortSimpleJump();

  bool isSimpleJumpActive() const;

  SimpleJumpPhase getSimpleJumpPhase() const { return simple_jump_phase; }
  SimpleJumpStage getSimpleJumpStage() const { return simple_jump_stage; }

private:
  int activeLegsCount() const;

  // Sends the same local foot target to every active leg.
  bool moveAllActiveLegsTo( Vector3 const& target );

  // Returns true only if every active leg has valid feedback and is inside
  // target_tolerance_m. max_distance_m is useful for timeout diagnostics.
  bool allActiveLegsReached(
    Vector3 const& target,
    Real& max_distance_m,
    int& feedback_errors
  );

  void startPrepare( u32 now_ms );

  void startSimpleJumpPhase(
    SimpleJumpPhase phase,
    Vector3 const& target,
    u32 now_ms
  );

  void startWaitingForLegs( u32 now_ms );

  bool updatePrepare(
    u32 now_ms,
    Vector3 const& crouch_pos
  );

  bool updateSimpleJumpSegment(
    u32 now_ms,
    SimpleJumpPhaseParams const& cur_phase,
    SimpleJumpPhaseParams const& next_phase,
    Vector3 const& next_target
  );

  bool updateWaitingForLegs(
    u32 now_ms,
    u32 timeout_start_ms,
    u32 timeout_ms,
    SimpleJumpPhase next_phase,
    Vector3 const& next_target
  );

  bool checkPhaseTargetsReachable( SimpleJumpParams const& params ) const;

  bool fail( char const* reason );

  static Real simpleJumpSmoothStep ( Real t );
  static Real simpleJumpFastCurve  ( Real t );
};

