#pragma once

#include "Timer/cur_time.h"
#include "Dbg/dbg.h"
#include "app_config.h"


// Fixed-rate tick of the control loop: busy-waits for the next APP_LOOP_PERIOD_US, returns dt in seconds.
// A tick longer than APP_LOOP_MAX_DT_US is logged (and through the error hook shown on the screen) and clamped,
// so one slow tick can never feed the controller a huge dt.
class ControlLoopTimer
{
private:
  u32 prev_us;

public:
  ControlLoopTimer() : prev_us( curMicrosecond() ) {}

  // Call right before the loop starts, so the first tick does not include the start-up time.
  void restart() { prev_us = curMicrosecond(); }

  // out_raw_us: the real length of the tick, for the loop statistics.
  Real waitNextTick( u32& out_raw_us )
  {
    u32 now_us;
    u32 elapsed_us;

    do
    {
      now_us     = curMicrosecond();
      elapsed_us = now_us - prev_us;
    } while ( elapsed_us < APP_LOOP_PERIOD_US );

    prev_us    = now_us;
    out_raw_us = elapsed_us;

    if ( elapsed_us > APP_LOOP_MAX_DT_US )
    {
      logErr( "Main loop: tick of %lu us", (unsigned long)elapsed_us );
      elapsed_us = APP_LOOP_MAX_DT_US;
    }

    return Real( elapsed_us ) * Real( 1.0e-6 );
  }
};
