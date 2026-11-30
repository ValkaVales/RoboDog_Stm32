#include "dog_consts.h"
#include "dog_platform.h"


char const* modeName( RobotMovingMode mode )
{
  switch ( mode )
  {
  case RobotMovingMode::HOLD                  : return "Hold";
  case RobotMovingMode::GOAL_POINTS           : return "Goal Points";
  case RobotMovingMode::PHASE_BASED_PARAMETRIC: return "Phase-based Gait";
  case RobotMovingMode::SIMPLE_JUMPING        : return "Jumping test";
  case RobotMovingMode::SLOW_SQUAT            : return "Slow Squat";
  case RobotMovingMode::STRAIGHT_LEGS         : return "Straight Legs";
  case RobotMovingMode::LEG_CALIBRATION       : return "Leg Calibration";
  case RobotMovingMode::ZERO_CALIBRATION      : return "Zero Calibration";
  default:
    DOG_LOG_ERR( "Unknown moving mode %d", (int)mode );
    break;
  }
  return nullptr;
}

