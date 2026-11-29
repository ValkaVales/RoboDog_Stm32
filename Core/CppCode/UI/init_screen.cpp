#include "init_screen.h"
#include "color_scheme.h"
#include <stdio.h>
#include <string.h>


#ifdef USE_SCREEN_BUFFERING
  #define INIT_BUFFERED  true
#else
  #define INIT_BUFFERED  false
#endif

static const i16 SCREEN_W = 320;

static const i16 Y_TITLE  =   2;
static const i16 Y_STAGE  =  32;
static const i16 Y_LEGEND = 201;
static const i16 Y_NOTE   = 214;
static const i16 Y_ERROR  = 227;
static const i16 LINE_H   =  11;
static const int LINE_CHARS = 45;  // 320 px / 7 px

// The robot from above, the front up: left legs on the left of the screen.
static const i16 BODY_X = 132, BODY_Y = 60, BODY_W = 56, BODY_H = 136;
static const i16 ROW_Y[2] = { BODY_Y + 24, BODY_Y + BODY_H - 24 };   // the centre lines of the front and the rear legs
static const i16 BOX  = 24;   // a drive's square
static const i16 GAP  =  4;

static char const  JOINT_LETTERS[3] = { 'A', 'H', 'K' };
static char const* const LEG_LABELS[LEGS_COUNT] = { "FL", "FR", "RL", "RR" };

static bool isLeftLeg ( int leg ) { return leg == 0 || leg == 2; }  // DogLegId: FL, FR, RL, RR
static bool isFrontLeg( int leg ) { return leg == 0 || leg == 1; }

// What a state looks like: the square, its letter, its outline.
static void stateColors( InitMotorState s, MyColor& fill, MyColor& letter, MyColor& outline )
{
  outline = COLOR_WHITE;
  switch ( s )
  {
  case InitMotorState::NOT_USED: fill = BK_COLOR;       letter = COLOR_DARKGREY; outline = COLOR_DARKGREY; break;
  case InitMotorState::WAITING:  fill = COLOR_DARKGREY; letter = COLOR_WHITE;    break;
  case InitMotorState::WORKING:  fill = COLOR_YELLOW;   letter = COLOR_BLACK;    break;
  case InitMotorState::OK:       fill = COLOR_GREEN;    letter = COLOR_BLACK;    break;
  default:                       fill = COLOR_RED;      letter = COLOR_WHITE;    break; // FAILED
  }
}


InitScreen::InitScreen( MyGraphics& gr )
  : gr ( gr )
{
  for ( auto& leg : shown )
    for ( InitMotorState& s : leg )
      s = InitMotorState::WAITING;
}

void InitScreen::begin()
{
#ifdef USE_SCREEN_BUFFERING
  gr.waitForPreviousDMA();
#endif

  gr.fillScreen( BK_COLOR, INIT_BUFFERED );

  text( 4, Y_TITLE, "INIT", MyFont::FONT_16_26, TITLE_COLOR, BK_COLOR );

  drawBody();
  for ( int leg = 0; leg < LEGS_COUNT; ++leg )
    drawLeg( leg );
  drawLegend();
}

// ------------------------------------------------------------------------------------------------- InitProgress

void InitScreen::stage( int number, int count, char const* title )
{
  stage_number = number;
  stage_count  = count;
  snprintf( stage_title, sizeof(stage_title), "%s", title ? title : "" );

  char s[16];
  snprintf( s, sizeof(s), "INIT %d/%d", number, count );
  drawTitle( s, TITLE_COLOR );
  drawStage( STATUS_BUSY_COLOR );
}

void InitScreen::motor( int leg, int joint, InitMotorState state )
{
  if ( leg < 0 || leg >= LEGS_COUNT || joint < 0 || joint >= 3 )
    return;

  if ( shown[leg][joint] == state )
    return;

  shown[leg][joint] = state;
  drawMotor( leg, joint );
}

void InitScreen::note( char const* text_line )
{
  drawLine( Y_NOTE, text_line, COLOR_WHITE );
}

// The cause takes both bottom lines if it needs them ("Front Right abduction (CAN0 #4): index search timeout" is 53 characters):
// what was going on does not matter any more. Broken at the last space that fits.
void InitScreen::error( char const* text_line )
{
  const char* t = text_line ? text_line : "";
  const int len = (int)strlen( t );

  if ( len <= LINE_CHARS )
  {
    drawLine( Y_ERROR, t, STATUS_FAULT_COLOR );
    return;
  }

  int cut = LINE_CHARS;
  for ( int i = LINE_CHARS; i > LINE_CHARS / 2; --i )
    if ( t[i] == ' ' )
    {
      cut = i;
      break;
    }

  char first[LINE_CHARS + 1];
  snprintf( first, sizeof(first), "%.*s", cut, t );
  drawLine( Y_NOTE , first, STATUS_FAULT_COLOR );
  drawLine( Y_ERROR, t[cut] == ' ' ? t + cut + 1 : t + cut, STATUS_FAULT_COLOR );
}

void InitScreen::finished( bool ok )
{
  if ( ok )
  {
    drawTitle( "INIT OK", STATUS_OK_COLOR );
    return;
  }

  // Failed: the stage it failed in stays, in red, and the legend gives way to how to get the error list.
  char s[24];
  if ( stage_number > 0 )
    snprintf( s, sizeof(s), "INIT FAILED %d/%d", stage_number, stage_count );
  else
    snprintf( s, sizeof(s), "INIT FAILED" );
  drawTitle( s, STATUS_FAULT_COLOR );
  drawStage( STATUS_FAULT_COLOR );

  gr.fillRect( 0, Y_LEGEND, SCREEN_W, 10, BK_COLOR, INIT_BUFFERED );
  text( 4, Y_LEGEND, "any button: the error list", MyFont::FONT_7_10, COLOR_LIGHTGREY, BK_COLOR );
}

// ------------------------------------------------------------------------------------------------- drawing

void InitScreen::drawBody()
{
  gr.hollowRect( BODY_X    , BODY_Y    , BODY_W    , BODY_H    , COLOR_WHITE, INIT_BUFFERED );
  gr.hollowRect( BODY_X + 1, BODY_Y + 1, BODY_W - 2, BODY_H - 2, COLOR_WHITE, INIT_BUFFERED );

  // "front" inside, at the front edge: 5 characters of 7 px
  text( BODY_X + ( BODY_W - 5 * 7 ) / 2, BODY_Y + 5, "front", MyFont::FONT_7_10, COLOR_LIGHTGREY, BK_COLOR );
}

void InitScreen::drawLeg( int leg )
{
  const i16 y  = ROW_Y[ isFrontLeg( leg ) ? 0 : 1 ];
  const bool left = isLeftLeg( leg );

  // The bone: from the body out to the far edge of the knee's square, under the squares.
  const i16 x_body = left ? BODY_X - 1 : BODY_X + BODY_W;
  const i16 x_end  = left ? BODY_X - 3 * ( BOX + GAP ) : BODY_X + BODY_W + 3 * ( BOX + GAP ) - 1;
  for ( i16 dy = -1; dy <= 1; ++dy )
    gr.horizLine( left ? x_end : x_body, left ? x_body : x_end, y + dy, COLOR_LIGHTGREY, INIT_BUFFERED );

  for ( int j = 0; j < 3; ++j )
    drawMotor( leg, j );

  // FL / RL on the left of the knee, FR / RR on its right: 2 characters of 11 px
  const i16 x_label = left ? x_end - GAP - 22 : x_end + 1 + GAP;
  text( x_label, y - 9, LEG_LABELS[leg], MyFont::FONT_11_18, COLOR_WHITE, BK_COLOR );
}

void InitScreen::motorBox( int leg, int joint, i16& x, i16& y )
{
  // From the body out: abduction, hip, knee.
  const i16 offset = GAP + joint * ( BOX + GAP );
  x = isLeftLeg( leg ) ? BODY_X - offset - BOX : BODY_X + BODY_W + offset;
  y = ROW_Y[ isFrontLeg( leg ) ? 0 : 1 ] - BOX / 2;
}

void InitScreen::drawMotor( int leg, int joint )
{
  i16 x, y;
  motorBox( leg, joint, x, y );

  MyColor fill, letter, outline;
  stateColors( shown[leg][joint], fill, letter, outline );

  gr.fillRect  ( x + 1, y + 1, BOX - 2, BOX - 2, fill, INIT_BUFFERED );
  gr.hollowRect( x, y, BOX, BOX, outline, INIT_BUFFERED );

  const char s[2] = { JOINT_LETTERS[joint], '\0' };
  text( x + ( BOX - 11 ) / 2 + 1, y + ( BOX - 18 ) / 2, s, MyFont::FONT_11_18, letter, fill );
}

void InitScreen::drawLegend()
{
  struct Item { InitMotorState state; char const* label; };
  static const Item ITEMS[] = {
    { InitMotorState::WAITING , "wait"   },
    { InitMotorState::WORKING , "now"    },
    { InitMotorState::OK      , "ok"     },
    { InitMotorState::FAILED  , "failed" },
    { InitMotorState::NOT_USED, "off"    },
  };

  i16 x = 4;
  for ( Item const& it : ITEMS )
  {
    MyColor fill, letter, outline;
    stateColors( it.state, fill, letter, outline );

    gr.fillRect  ( x + 1, Y_LEGEND + 1, 6, 6, fill, INIT_BUFFERED );
    gr.hollowRect( x, Y_LEGEND, 8, 8, outline, INIT_BUFFERED );
    text( x + 11, Y_LEGEND, it.label, MyFont::FONT_6_8, COLOR_LIGHTGREY, BK_COLOR );

    x += 11 + (i16)strlen( it.label ) * 6 + 12;
  }
}

void InitScreen::drawTitle( char const* title, MyColor color )
{
  gr.fillRect( 0, 0, SCREEN_W, 28, BK_COLOR, INIT_BUFFERED );
  text( 4, Y_TITLE, title, MyFont::FONT_16_26, color, BK_COLOR );
}

void InitScreen::drawStage( MyColor color )
{
  gr.fillRect( 0, Y_STAGE, SCREEN_W, 18, BK_COLOR, INIT_BUFFERED );
  text( 4, Y_STAGE, stage_title, MyFont::FONT_11_18, color, BK_COLOR );
}

void InitScreen::drawLine( i16 y, char const* text_line, MyColor color )
{
  char s[LINE_CHARS + 1];
  snprintf( s, sizeof(s), "%s", text_line ? text_line : "" );

  gr.fillRect( 0, y, SCREEN_W, LINE_H, BK_COLOR, INIT_BUFFERED );
  text( 2, y, s, MyFont::FONT_7_10, color, BK_COLOR );
}

void InitScreen::text( i16 x, i16 y, char const* s, MyFont font, MyColor color, MyColor bk )
{
  TextAttr attr;
  attr.font     = fontStructFromFont( font );
  attr.color    = color;
  attr.bk_color = bk;
  attr.origin_x = x;
  attr.origin_y = y;

  gr.drawString( attr, s, INIT_BUFFERED, 1 );
}
