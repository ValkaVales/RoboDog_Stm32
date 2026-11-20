#include "physical_ui.h"
#include "Config/pin_config.h"
#include "zygo/dbg/useful_macros.h"


PhysicalUi::PhysicalUi( PhysUiCallback & callback )
  : callback ( callback )

  , but_left  ( BUTTON_LEFT_PORT  , BUTTON_LEFT_PIN   )
  , but_right ( BUTTON_RIGHT_PORT , BUTTON_RIGHT_PIN  )
  , but_ok    ( BUTTON_OK_PORT    , BUTTON_OK_PIN     )
{
}

PhysicalUi::~PhysicalUi()
{
}

void PhysicalUi::update()
{
  //logg( "PhysicalUi::update()  %s", B2STR(but_right.read()) );

  const int held = (int)but_left.isPressed() + (int)but_right.isPressed() + (int)but_ok.isPressed();

  // Always read, so every button keeps track of its own press - also while the presses are not passed on.
  const bool left  = but_left .read();
  const bool right = but_right.read();
  const bool ok    = but_ok   .read();

  // Two at once is the stop (once held long enough) and nothing else: neither button acts as itself while they are down together,
  // an OK waiting for its release is dropped, and no long press follows when one of them is let go.
  if ( held >= 2 )
  {
    if ( stop_hold_polls < STOP_HOLD_POLLS && ++stop_hold_polls == STOP_HOLD_POLLS )
      callback.onStop_ButtonsPressed();

    ok_pending = false;
    long_done  = true;
    long_polls = 0;
    return;
  }

  stop_hold_polls = 0;

  if ( left )
    callback.onLeft_ButtonPressed();

  if ( right )
    callback.onRight_ButtonPressed();

  if ( ok )
    ok_pending = true;

  if ( left || right || ok )
    long_polls = 0; // a new press: the long press is counted from here

  if ( held == 1 )
  {
    if ( !long_done && ++long_polls >= LONG_PRESS_POLLS )
    {
      long_done  = true;
      ok_pending = false;
      callback.onLong_ButtonHeld();
    }
    return;
  }

  // All buttons up.
  if ( ok_pending )
  {
    ok_pending = false;
    callback.onOk_ButtonPressed();
  }

  long_polls = 0;
  long_done  = false;
}
