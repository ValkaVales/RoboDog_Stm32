#pragma once

#include <array>
#include <zygo/math/vector/vec3.h>
#include "robot_dog_leg.h"


enum class SimpleJumpPhase : u8
{
  IDLE,

  // Move all active legs to the normal standing point before starting.
  PREPARE,

  CROUCH,
  PUSH,
  TUCK,
  LAND,
  RECOVER,

  // A short pause at stand_pos before the next repeated jump.
  REPEAT_PAUSE,

  FAILED
};


enum class SimpleJumpStage : u8
{
  MOVING,
  WAITING_FOR_LEGS,
  HOLDING
};


struct SimpleJumpParams
{
  // Normal foot standing point in the local coordinates of every leg.
  Vector3 stand_pos;

  // All offsets are measured from stand_pos.
  //
  // For a coordinate system where -Z points downwards:
  //
  // crouch_dz > 0 — shorten the leg;
  // push_dz   < 0 — extend the leg;
  // tuck_dz   > 0 — tuck the leg;
  // land_dz   < 0 — extend the leg slightly for landing.
  Real crouch_dz_m;
  Real push_dz_m;
  Real tuck_dz_m;
  Real land_dz_m;

  // Duration of the commanded trajectory.
  // After this duration expires, the controller holds the exact endpoint and waits until every active leg has actually reached it.
  u32 crouch_duration_ms;
  u32 push_duration_ms;
  u32 tuck_duration_ms;
  u32 land_duration_ms;
  u32 recover_duration_ms;

  // Maximum time to reach stand_pos before the first jump.
  u32 prepare_timeout_ms;

  // Maximum additional waiting time after any trajectory has finished.
  u32 arrival_timeout_ms;

  // Pause at stand_pos before starting the next jump.
  u32 repeat_pause_ms;

  // A leg is considered to have reached the target when the current foot
  // position is no farther than this distance from it.
  Real target_tolerance_m;

  SimpleJumpParams();
};


class SimpleJumpController
{
private:
  static constexpr int LEGS_COUNT = 4;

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
    u32 duration_ms,
    SimpleJumpPhase next_phase,
    Vector3 const& next_target,
    bool use_fast_curve
  );

  bool updateWaitingForLegs(
    u32 now_ms,
    u32 timeout_ms,
    SimpleJumpPhase next_phase,
    Vector3 const& next_target
  );

  bool fail( char const* reason );

  static Real simpleJumpSmoothStep ( Real t );
  static Real simpleJumpFastCurve  ( Real t );
};

