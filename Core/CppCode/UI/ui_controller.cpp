#include "ui_controller.h"
#include "color_scheme.h"
#include "Dbg/dbg.h"
#include <stdio.h>
#include <string.h>


#ifdef USE_SCREEN_BUFFERING
  #define UI_FLAGS     GrFlags::GRF_BUFFERED
  #define UI_BUFFERED  true
#else
  #define UI_FLAGS     GrFlags::GRF_DIRECT
  #define UI_BUFFERED  false
#endif

static const i16 Y_TITLE        =   0;
static const i16 Y_MODE_LABEL   =  30;
static const i16 Y_MODE         =  42;
static const i16 Y_NEXT_LABEL   =  72;
static const i16 Y_NEXT         =  84;
static const i16 Y_STATUS       = 108;
static const i16 Y_ERRORS_LABEL = 130;
static const i16 Y_ERRORS       = 142;
static const i16 ERROR_LINE_H   =  12;


UiController::UiController( MyGraphics & gr, bool show )
  : gr          ( gr )
  , background  ( gr, BK_COLOR, show )

  , txt_title       ( gr, 0, Y_TITLE , 320, 26, TITLE_COLOR       , BK_COLOR, BK_COLOR, "Zygo Bot 0.0.1", MyFont::FONT_16_26,  0, UI_FLAGS, show )
  , txt_current_mode( gr, 0, Y_MODE  , 320, 26, CURRENT_MODE_COLOR, BK_COLOR, BK_COLOR, "-"             , MyFont::FONT_16_26, 32, UI_FLAGS, show )
  , txt_desired_mode( gr, 0, Y_NEXT  , 320, 18, DESIRED_MODE_COLOR, BK_COLOR, BK_COLOR, "-"             , MyFont::FONT_11_18, 32, UI_FLAGS, show )
  , txt_status      ( gr, 0, Y_STATUS, 320, 18, STATUS_OK_COLOR   , BK_COLOR, BK_COLOR, "starting..."   , MyFont::FONT_11_18, 32, UI_FLAGS, show )
{
  if ( show )
    redraw( true );
}

UiController::~UiController()
{
}

void UiController::redraw( bool force_redraw_bk )
{
#ifdef USE_SCREEN_BUFFERING
  gr.waitForPreviousDMA();
#endif

  if ( force_redraw_bk )
    background.redraw();

  txt_title.redraw( force_redraw_bk );
  txt_current_mode.redraw( force_redraw_bk );
  txt_desired_mode.redraw( force_redraw_bk );
  txt_status      .redraw( force_redraw_bk );

  gr.printInRect( 0, Y_MODE_LABEL  , 320, 12, CURRENT_MODE_COLOR, BK_COLOR, "mode:"                 , MyFont::FONT_7_10, UI_BUFFERED );
  gr.printInRect( 0, Y_NEXT_LABEL  , 320, 12, DESIRED_MODE_COLOR, BK_COLOR, "next (Left/Right, OK):", MyFont::FONT_7_10, UI_BUFFERED );
  gr.printInRect( 0, Y_ERRORS_LABEL, 320, 12, ERROR_COLOR       , BK_COLOR, "errors: 0"             , MyFont::FONT_7_10, UI_BUFFERED );
}

void UiController::redrawCurrentMode( RobotMovingMode current_mode )
{
  snprintf( txt_current_mode.getStr(), 32, "%s", modeName( current_mode ) );
  txt_current_mode.redraw();
}

void UiController::redrawDesiredMode( RobotMovingMode desired_mode )
{
  snprintf( txt_desired_mode.getStr(), 32, "%s", modeName( desired_mode ) );
  txt_desired_mode.redraw();
}

void UiController::redrawStatus( char const* text, MyColor color )
{
  snprintf( txt_status.getStr(), 32, "%s", text );
  txt_status.setColor( color );
  txt_status.redraw( false, true ); // the colour may have changed with the same text
}

void UiController::redrawErrorCount( u32 count )
{
  char s[24];
  snprintf( s, sizeof(s), "errors: %-8lu", (unsigned long)count );
  gr.printInRect( 0, Y_ERRORS_LABEL, 320, 12, ERROR_COLOR, BK_COLOR, s, MyFont::FONT_7_10, UI_BUFFERED );
}

void UiController::redrawErrorLine( int line, char const* text )
{
  if ( line < 0 || line >= ERROR_LINES )
    return;

  // Padded to the full width: the spaces overwrite whatever a longer previous line left there.
  char s[ERROR_LINE_CHARS + 1];
  snprintf( s, sizeof(s), "%-45.45s", text ? text : "" );

  gr.printInRect( 0, Y_ERRORS + line * ERROR_LINE_H, 320, ERROR_LINE_H, ERROR_COLOR, BK_COLOR, s, MyFont::FONT_7_10, UI_BUFFERED );
}
