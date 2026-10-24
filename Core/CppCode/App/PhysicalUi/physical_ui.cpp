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

  if ( but_left.read() )
    callback.onLeft_ButtonPressed();

  if ( but_right.read() )
    callback.onRight_ButtonPressed();

  if ( but_ok.read() )
    callback.onOk_ButtonPressed();
}

