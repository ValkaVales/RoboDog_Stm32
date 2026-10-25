#include "ui_controller.h"
#include "color_scheme.h"
#include "Dbg/dbg.h"
#include <stdio.h>


UiController::UiController( MyGraphics & gr, bool show )
  : gr          ( gr )
  , background  ( gr, BK_COLOR, show )

#ifdef USE_SCREEN_BUFFERING
  , txt_title       ( gr, 0,   0, 320, 30, TITLE_COLOR       , BK_COLOR, BK_COLOR, "Zygo Bot 0.0.1" , MyFont::FONT_16_26,  0, GrFlags::GRF_BUFFERED, show )
  , txt_current_mode( gr, 0,  50, 320, 30, CURRENT_MODE_COLOR, BK_COLOR, BK_COLOR, "current mode"   , MyFont::FONT_16_26, 32, GrFlags::GRF_BUFFERED, show )
  , txt_desired_mode( gr, 0, 100, 320, 30, DESIRED_MODE_COLOR, BK_COLOR, BK_COLOR, "desired mode"   , MyFont::FONT_11_18, 32, GrFlags::GRF_BUFFERED, show )
#else
  , txt_title       ( gr, 0,   0, 320, 30, TITLE_COLOR       , BK_COLOR, BK_COLOR, "Zygo Bot 0.0.1" , MyFont::FONT_16_26,  0, GrFlags::GRF_DIRECT, show )
  , txt_current_mode( gr, 0,  50, 320, 30, CURRENT_MODE_COLOR, BK_COLOR, BK_COLOR, "current mode"   , MyFont::FONT_16_26, 32, GrFlags::GRF_DIRECT, show )
  , txt_desired_mode( gr, 0, 100, 320, 30, DESIRED_MODE_COLOR, BK_COLOR, BK_COLOR, "desired mode"   , MyFont::FONT_11_18, 32, GrFlags::GRF_DIRECT, show )
#endif
{
  if ( show )
    redraw( true );
}

UiController::~UiController()
{
}

void UiController::redraw( bool force_redraw_bk )
{
  //logg( "UiController::redraw()" );

#ifdef USE_SCREEN_BUFFERING
  gr.waitForPreviousDMA();
#endif

  if ( force_redraw_bk )
    background.redraw();

  txt_title.redraw( force_redraw_bk );

  txt_current_mode.redraw( force_redraw_bk );
  txt_desired_mode.redraw( force_redraw_bk );

  gr.printInRect( 0, 30, 320, 20, CURRENT_MODE_COLOR, BK_COLOR, "current mode:", MyFont::FONT_7_10, true );
  gr.printInRect( 0, 80, 320, 20, DESIRED_MODE_COLOR, BK_COLOR, "desired mode:", MyFont::FONT_7_10, true );

  gr.printInRect( 0, 150, 320, 20, DESIRED_MODE_COLOR, BK_COLOR, "Press Left and Right buttons to choose", MyFont::FONT_7_10, true );

  //gr.hollowRect( 0, 0, 190, 112, BORDER_COLOR, true );
}

void UiController::redrawAllDirect( bool force_redraw_bk )
{
  background.redrawDirect();
}


void UiController::redrawCurrentMode( RobotMovingMode current_mode )
{
  sprintf( txt_current_mode.getStr(), "%s", modeName(current_mode) );
  txt_current_mode.redraw();
}

void UiController::redrawDesiredMode( RobotMovingMode desired_mode )
{
  sprintf( txt_desired_mode.getStr(), "%s", modeName(desired_mode) );
  txt_desired_mode.redraw();
}

