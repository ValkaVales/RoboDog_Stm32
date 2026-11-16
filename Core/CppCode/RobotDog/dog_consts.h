#pragma once

#include <zygo/core/types.h>

using namespace zygo;


constexpr int LEGS_COUNT          = 4;
constexpr int JOINTS_IN_ONE_LEG   = 3;
constexpr int JOINTS_COUNT        = LEGS_COUNT * JOINTS_IN_ONE_LEG;

constexpr u32 MAX_ENCODER_AGE_MS   = 100;
constexpr u32 MAX_HEARTBEAT_AGE_MS = 350;

// How long the control loop may fail to hand a position target to the CAN layer (TX FIFO full) before that counts as a fault.
// The loop sends every 2 ms, so one busy moment on the bus used to disarm the whole robot at once, while the feedback side
// tolerates 100 ms of silence. Kept well below MAX_ENCODER_AGE_MS: a bus that is really dead still faults on the feedback first or right after.
constexpr u32 MAX_COMMAND_TX_GAP_MS = 40;


enum class DogLegId
{
  FrontLeft   = 0,
  FrontRight  = 1,
  RearLeft    = 2,
  RearRight   = 3
};

enum class RobotMovingMode
{
  HOLD, // stay in startup stand (commissioning-safe mode)
  GOAL_POINTS,
  PHASE_BASED_PARAMETRIC,
  SIMPLE_JUMPING,
  SLOW_SQUAT, // slow squats on all legs: a load test of the joints on the real robot
  STRAIGHT_LEGS, // every joint at zero: the legs straight and vertical. For checking the zeros and for weighing the robot.
};


char const* modeName( RobotMovingMode mode );

