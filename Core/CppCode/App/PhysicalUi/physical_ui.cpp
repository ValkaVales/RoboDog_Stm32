#include "physical_ui.h"
#include "Config/pin_config.h"
#include "zygo/debug/useful_macros.h"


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

  // Two at once is the stop (once held long enough) and nothing else: neither button acts as itself while they are down together.
  if ( held >= 2 )
  {
    if ( stop_hold_polls < STOP_HOLD_POLLS && ++stop_hold_polls == STOP_HOLD_POLLS )
      callback.onStop_ButtonsPressed();

    return;
  }

  stop_hold_polls = 0;

  if ( left )
    callback.onLeft_ButtonPressed();

  if ( right )
    callback.onRight_ButtonPressed();

  if ( ok )
    callback.onOk_ButtonPressed();
}

