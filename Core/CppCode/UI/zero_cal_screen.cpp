#include "zero_cal_screen.h"
#include "color_scheme.h"
#include <stdio.h>
#include <math.h>


#ifdef USE_SCREEN_BUFFERING
  #define ZC_BUFFERED  true
#else
  #define ZC_BUFFERED  false
#endif

static const i16 SCREEN_W = 320;
static const i16 LINE_H   =  11;               // FONT_7_10
static const i16 ROW_Y0   =  60, ROW_H = 24;   // FONT_11_18 rows
static const i16 LABEL_X  =   8;
static const i16 COL_X[ZeroCalibrationController::JOINTS] = { 60, 150, 240 };

static char const* const LEG_LABELS [LEGS_COUNT] = { "FL", "FR", "RL", "RR" };
static char const* const JOINT_HEADS[3]          = { " Abd", " Hip", " Knee" };


ZeroCalScreen::ZeroCalScreen( MyGraphics& gr )
  : gr ( gr )
{
}

void ZeroCalScreen::begin( ZeroCalibrationController const& cal )
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
    for ( int j = 0; j < ZeroCalibrationController::JOINTS; ++j )
      res[i][j] = cal.result( i, j );

  weight_kg    = cal.weightKg();
  piece        = 0;
  last_draw_ms = 0;
}

void ZeroCalScreen::update( u32 now_ms )
{
  if ( piece < 0 )
    return;

  if ( last_draw_ms != 0 && now_ms - last_draw_ms < MIN_DRAW_INTERVAL_MS )
    return;

  last_draw_ms = now_ms ? now_ms : 1;

  if ( drawPiece( piece ) )
    ++piece;
  else
    piece = -1; // all drawn
}

bool ZeroCalScreen::drawPiece( int k )
{
  char s[64];

  switch ( k )
  {
  case 0:
#ifdef USE_SCREEN_BUFFERING
    gr.waitForPreviousDMA();
#endif
    gr.fillScreen( BK_COLOR, ZC_BUFFERED );
    return true;

  case 1:
    text( 4, 2, "ZERO CAL", MyFont::FONT_16_26, TITLE_COLOR );
    text( 270, 10, "deg", MyFont::FONT_11_18, COLOR_LIGHTGREY );
    return true;

  case 2:
    for ( int j = 0; j < ZeroCalibrationController::JOINTS; ++j )
      text( COL_X[j], 36, JOINT_HEADS[j], MyFont::FONT_11_18, DESIRED_MODE_COLOR );
    return true;

  case 3: case 4: case 5: case 6:
    drawRow( k - 3 );
    return true;

  case 7:
    {
      // The weight each leg saw: the mean over its drives that were measured.
      int n = snprintf( s, sizeof(s), "seen kg:" );
      for ( int i = 0; i < LEGS_COUNT && n < (int)sizeof(s); ++i )
      {
        Real sum = 0.0f; int cnt = 0;
        for ( int j = 0; j < ZeroCalibrationController::JOINTS; ++j )
          if ( res[i][j].measured ) { sum += res[i][j].weight_kg; ++cnt; }
        n += cnt ? snprintf( s + n, sizeof(s) - n, " %s %0.2f", LEG_LABELS[i], (double)( sum / cnt ) )
                 : snprintf( s + n, sizeof(s) - n, " %s --", LEG_LABELS[i] );
      }
      line( 164, s, COLOR_WHITE );
    }
    return true;

  case 8:
    {
      Real worst = 0.0f;
      for ( auto const& leg : res )
        for ( auto const& r : leg )
          if ( r.valid && r.sigma_deg > worst )
            worst = r.sigma_deg;
      snprintf( s, sizeof(s), "noise up to +-%0.2f deg (expected %0.1f kg)", (double)worst, (double)weight_kg );
      line( 177, s, COLOR_LIGHTGREY );
    }
    return true;

  case 9:
    line( 201, "new addon = addon in use + this (UART: lines)", COLOR_WHITE );
    return true;

  case 10:
    line( 214, "valid only if the body was level", COLOR_LIGHTGREY );
    return true;

  case 11:
    line( 227, "any button: back", DESIRED_MODE_COLOR );
    return true;

  default:
    return false;
  }
}

void ZeroCalScreen::drawRow( int leg )
{
  const i16 y = ROW_Y0 + leg * ROW_H;

  text( LABEL_X, y, LEG_LABELS[leg], MyFont::FONT_11_18, TITLE_COLOR );

  for ( int j = 0; j < ZeroCalibrationController::JOINTS; ++j )
  {
    ZeroCalibrationController::Result const& r = res[leg][j];
    char s[16];
    MyColor color;

    if ( !r.valid )
    {
      snprintf( s, sizeof(s), "  -- " );
      color = COLOR_RED;
    } else
    {
      snprintf( s, sizeof(s), "%+5.2f", (double)r.zero_deg );
      const Real a = fabsf( (float)r.zero_deg );
      color = a < 0.3f ? COLOR_GREEN : a < 1.0f ? COLOR_YELLOW : COLOR_ORANGE;
    }

    text( COL_X[j], y, s, MyFont::FONT_11_18, color );
  }
}

void ZeroCalScreen::line( i16 y, char const* s, MyColor color )
{
  gr.fillRect( 0, y, SCREEN_W, LINE_H, BK_COLOR, ZC_BUFFERED );
  text( 2, y, s, MyFont::FONT_7_10, color );
}

void ZeroCalScreen::text( i16 x, i16 y, char const* s, MyFont font, MyColor color )
{
  TextAttr attr;
  attr.font     = fontStructFromFont( font );
  attr.color    = color;
  attr.bk_color = BK_COLOR;
  attr.origin_x = x;
  attr.origin_y = y;

  gr.drawString( attr, s, ZC_BUFFERED, 1 );
}
