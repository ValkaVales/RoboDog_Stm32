#pragma once

#include <zygo/core/types.h>

using namespace zygo;


constexpr int LEGS_COUNT          = 4;
constexpr int JOINTS_IN_ONE_LEG   = 3;
constexpr int JOINTS_COUNT        = LEGS_COUNT * JOINTS_IN_ONE_LEG;

constexpr u32 MAX_ENCODER_AGE_MS   = 100;
constexpr u32 MAX_HEARTBEAT_AGE_MS = 350;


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
};


char const* modeName( RobotMovingMode mode );

