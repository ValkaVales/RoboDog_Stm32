#include "dog_consts.h"
#include "Dbg/dbg.h"


char const* modeName( RobotMovingMode mode )
{
  switch ( mode )
  {
  case RobotMovingMode::HOLD                  : return "Hold"                  ;
  case RobotMovingMode::GOAL_POINTS           : return "Goal Points"           ;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC: return "Phase-based Parametric";
  case RobotMovingMode::SIMPLE_JUMPING        : return "Jumping test"          ;
  default:
    logErr( "Unknown moving mode %d", mode );
    break;
  }
  return nullptr;
}

