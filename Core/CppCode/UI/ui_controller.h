#pragma once

#include "Display/UI/ui_background.h"
#include "Display/UI/ui_text.h"
#include "Display/UI/ui_button.h"
#include "RobotDog/dog_consts.h"


// The operator screen, 320 x 240. Only DRAWS - what to show and when is decided by OperatorUi.
//
//     0  Zygo Bot                         title
//    30  mode:                            label
//    42  Gait march                       current mode (and gait)
//    72  next (Left/Right, OK):           label
//    84  Hold                             the item OK would switch to
//   108  OK / last steps... / -> X ... / FAULT ... / lying down ...   status, STATUS_CHARS characters
//   130  errors: N                        label
//   142  8 lines of the newest errors, newest on top
//
// Every redraw*() draws at once (direct SPI, a few ms for one line) - call them one at a time from the main loop.
class UiController
{
public:
  static const int ERROR_LINES     = 8;
  static const int ERROR_LINE_CHARS = 45; // 320 px / 7 px
  static const int STATUS_CHARS     = 29; // 320 px / 11 px (FONT_11_18): what does not fit is simply not on the screen

private:
  MyGraphics & gr;

  UiBackground background;
  UiText txt_title;

  UiText txt_current_mode;
  UiText txt_desired_mode;
  UiText txt_status;

public:
  UiController( MyGraphics & gr, bool show = false );
  ~UiController();

  // The whole screen: background, labels and every text. Slow (full screen) - once at start-up.
  void redraw( bool force_redraw_bk = false );

  void redrawCurrentMode( char const* text ); // up to 20 characters fit (FONT_16_26)
  void redrawDesiredMode( char const* text );
  void redrawStatus     ( char const* text, MyColor color );

  void redrawErrorCount( u32 count );
  void redrawErrorLine ( int line, char const* text ); // line 0 = top = newest; "" clears it
};
