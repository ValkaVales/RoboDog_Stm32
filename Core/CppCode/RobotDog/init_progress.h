#pragma once

#include <zygo/core/types.h>

using namespace zygo;


// What the start-up (RobotDog::init()) tells whoever shows it: on the robot the screen (UI/init_screen.h), on the PC nobody.
// Legs in DogLegId order (FL, FR, RL, RR), joints 0 abduction, 1 hip, 2 knee.
// Called from inside init(), which blocks for seconds: an implementation draws at once, and only what has changed.

enum class InitMotorState : u8
{
  NOT_USED, // the leg has no hardware (app_config.h, APP_LEG_*_ENABLED)
  WAITING,  // not reached yet in the current stage
  WORKING,  // being worked on, or waited for, now
  OK,       // passed the current stage
  FAILED,
};

class InitProgress
{
public:
  virtual ~InitProgress() {}

  virtual void stage( int number, int count, char const* title ) = 0;   // "3/6 abduction index search"
  virtual void motor( int leg, int joint, InitMotorState state ) = 0;
  virtual void note ( char const* text ) = 0;                            // what is going on now, one short line
  virtual void error( char const* text ) = 0;                            // why it stopped, one short line
  virtual void finished( bool ok ) = 0;                                  // init() is about to return
};
