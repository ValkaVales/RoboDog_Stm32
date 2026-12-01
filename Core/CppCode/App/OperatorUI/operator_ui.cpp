#include <App/OperatorUI/operator_ui.h>
#include "../app_config.h"
#include "UI/color_scheme.h"
#include "Dbg/dbg.h"
#include <stdio.h>
#include <string.h>


enum StatusKind
{
  STATUS_OK        = 0,
  STATUS_SWITCHING = 1,
  STATUS_FAULT     = 2, // stopped by a fault, drives off
  STATUS_OVERRIDE  = 3,
  STATUS_FINISHING = 4,
  STATUS_FAULT_LANDING = 5, // a fault, the body is still being lowered
  STATUS_LYING_DOWN    = 6, // asked to lie down, on the way
  STATUS_DOWN          = 7, // ... and down, drives off
  STATUS_HOLD_ONLY     = 8, // healthy, but walking is switched off (RobotDog::restrictToHold())
  STATUS_PROMPT        = 9, // the mode has something to say: its progress, or what to do (RobotDog::operatorPrompt())
  STATUS_RELEASED      = 10, // stopped, and the drives handed over to USB (RobotDog::releaseDrives())
};

// "Front Left" -> "FL"; "-" (not leg-specific) -> "".
static void legInitials( char const* leg_name, char* out, int out_size )
{
  int n = 0;
  bool word_start = true;

  for ( char const* p = leg_name; p && *p && n < out_size - 1; ++p )
  {
    const bool letter = ( *p >= 'A' && *p <= 'Z' ) || ( *p >= 'a' && *p <= 'z' );
    if ( letter && word_start )
      out[n++] = *p;

    word_start = !letter;
  }

  out[n] = '\0';
}


OperatorUI::OperatorUI( UiController& screen )
  : screen  ( screen )
  , buttons ( *this )
{
  static const AppMenuItem MENU[] = APP_MENU_ITEMS;

  menu_size = (int)( sizeof(MENU) / sizeof(MENU[0]) );
  if ( menu_size > MAX_MENU_ITEMS )
    menu_size = MAX_MENU_ITEMS;

  for ( int i = 0; i < menu_size; ++i )
    menu[i] = MENU[i];

  static const AppMenuItem STOPPED_MENU[] = APP_STOPPED_MENU_ITEMS;

  stopped_menu_size = (int)( sizeof(STOPPED_MENU) / sizeof(STOPPED_MENU[0]) );
  if ( stopped_menu_size > MAX_MENU_ITEMS )
    stopped_menu_size = MAX_MENU_ITEMS;

  for ( int i = 0; i < stopped_menu_size; ++i )
    stopped_menu[i] = STOPPED_MENU[i];
}

bool OperatorUI::usesStoppedMenu() const
{
  return robot && robot->isStopped() && !robot->isLanding() && stopped_menu_size > 0;
}

AppMenuItem const& OperatorUI::activeMenuItem() const
{
  return usesStoppedMenu() ? stopped_menu[ stopped_menu_index ] : menu[ menu_index ];
}

void OperatorUI::menuLabel( AppMenuItem const& item, char* out, int out_size )
{
  if ( item.action == AppMenuAction::LIE_DOWN )
    snprintf( out, out_size, "Lie down" );
  else if ( item.action == AppMenuAction::RELEASE_DRIVES )
    snprintf( out, out_size, "Release drives (USB)" );
  else if ( item.action == AppMenuAction::KEEP_DRIVES_IDLE )
    snprintf( out, out_size, "Drives: keep IDLE" );
  else
    itemLabel( item.mode, item.gait, out, out_size );
}

void OperatorUI::itemLabel( RobotMovingMode mode, DogGaitType gait, char* out, int out_size )
{
  if ( mode == RobotMovingMode::PHASE_BASED_PARAMETRIC )
    snprintf( out, out_size, "Gait %s", GaitGenerator::gaitTypeName( gait ) );
  else
    snprintf( out, out_size, "%s", modeName( mode ) );
}

int OperatorUI::itemKey( RobotMovingMode mode, DogGaitType gait )
{
  return (int)mode * 64 + ( mode == RobotMovingMode::PHASE_BASED_PARAMETRIC ? (int)gait : 0 );
}

void OperatorUI::begin()
{
  errors.attachToLogErr();
}

void OperatorUI::attachRobot( RobotDog* robot )
{
  this->robot = robot;

  // The menu starts at the item the robot is in, if there is one.
  if ( robot )
    for ( int i = 0; i < menu_size; ++i )
      if ( menu[i].action == AppMenuAction::SWITCH_MODE
        && itemKey( menu[i].mode, menu[i].gait ) == itemKey( robot->movingMode(), robot->gaitType() ) )
        menu_index = i;

  desired_dirty    = true;
  shown_mode_key = -1;
  shown_status     = -1;
}

void OperatorUI::setStatusOverride( char const* text )
{
  snprintf( status_override, sizeof(status_override), "%s", text ? text : "" );
  shown_status = -1;
}

void OperatorUI::pauseDrawing( bool pause )
{
  if ( drawing_paused && !pause )
    full_redraw_pending = true;

  drawing_paused = pause;
}

// A button pressed while another screen is shown: this one comes back. true = the press is used up by that.
static bool resumeOnPress( bool& paused )
{
  if ( !paused )
    return false;

  paused = false;
  return true;
}

// ------------------------------------------------------------------------------------------------- buttons

void OperatorUI::onLeft_ButtonPressed()
{
  if ( resumeOnPress( drawing_paused ) )
  {
    full_redraw_pending = true;
    return;
  }

  const int size = activeMenuSize();
  if ( size == 0 )
    return;

  int& index = activeMenuIndex();
  index = ( index + size - 1 ) % size;
  desired_dirty = true;
}

void OperatorUI::onRight_ButtonPressed()
{
  if ( resumeOnPress( drawing_paused ) )
  {
    full_redraw_pending = true;
    return;
  }

  const int size = activeMenuSize();
  if ( size == 0 )
    return;

  int& index = activeMenuIndex();
  index = ( index + 1 ) % size;
  desired_dirty = true;
}

void OperatorUI::onOk_ButtonPressed()
{
  if ( resumeOnPress( drawing_paused ) )
  {
    full_redraw_pending = true;
    return;
  }

  if ( !robot || menu_size == 0 )
    return;

  // Stopped (a fault, lying down): nothing can be started. Once down, the stopped menu only hands the drives over to USB and back.
  if ( robot->isStopped() )
  {
    if ( !usesStoppedMenu() )
      return; // still lowering the body

    AppMenuItem const& item = activeMenuItem();
    char label[32];
    menuLabel( item, label, sizeof(label) );
    logg( "OperatorUi: OK -> %s", label );

    if ( item.action == AppMenuAction::RELEASE_DRIVES )
      robot->releaseDrives();
    else if ( item.action == AppMenuAction::KEEP_DRIVES_IDLE )
      robot->keepDrivesIdle();

    shown_status = -1;
    return;
  }

  AppMenuItem const& item = menu[ menu_index ];

  char label[32];
  menuLabel( item, label, sizeof(label) );
  logg( "OperatorUi: OK -> %s", label );

  // A refusal (HOLD only on a low battery) leaves an error line on the screen.
  if ( item.action == AppMenuAction::LIE_DOWN )
    robot->requestLieDown( "operator" );
  else if ( item.mode == RobotMovingMode::PHASE_BASED_PARAMETRIC )
    robot->requestGait( item.gait );
  else
    robot->requestMovingMode( item.mode );

  shown_status = -1;
}

// The emergency stop: any two buttons together, whatever the menu shows.
void OperatorUI::onStop_ButtonsPressed()
{
  stop_request = true;

  if ( resumeOnPress( drawing_paused ) )
    full_redraw_pending = true; // and on: the stop is never swallowed

  // Drives handed over to USB: the two buttons take them back - IDLE to every one of them, whatever odrivetool is doing with them.
  if ( robot && robot->drivesReleased() )
  {
    logg( "OperatorUi: two buttons together -> drives back to IDLE" );
    robot->keepDrivesIdle();
    shown_status = -1;
    return;
  }

  if ( !robot || robot->isStopped() )
    return;

  logg( "OperatorUi: two buttons together -> lie down NOW" );
  robot->requestLieDown( "buttons" );

  shown_status = -1;
}

// The safe stand: any one button held for 2 s, whatever the menu shows. From a gait it is the ordinary stop (the stride fades out,
// the feet step to neutral, then the stand); from the straight legs the knees bend back; a switch on its way is retargeted to HOLD;
// the feet being put down once more after a gait - that is cut short.
// The menu cursor goes to "Hold" too, so a hasty OK afterwards does not start again what was just left.
void OperatorUI::onLong_ButtonHeld()
{
  if ( resumeOnPress( drawing_paused ) )
    full_redraw_pending = true; // and on, as always

  if ( !robot || robot->isStopped() )
    return; // lying down or faulted: there is no stand to go to, and the status line says why

  for ( int i = 0; i < menu_size; ++i )
    if ( menu[i].action == AppMenuAction::SWITCH_MODE && menu[i].mode == RobotMovingMode::HOLD )
    {
      if ( menu_index != i )
      {
        menu_index    = i;
        desired_dirty = true;
      }
      break;
    }

  // On the way into HOLD after a gait, the feet still to be put down once more (RobotDog::FootResettle): the press cuts that short -
  // the foot in hand is put down, the body comes back to the middle, and the robot just stands.
  const bool settling = robot->isSettlingFeet();

  if ( robot->requestedMode() == RobotMovingMode::HOLD && !settling )
  {
    logg( "OperatorUi: long press -> Hold (already %s)", robot->isChangingMode() ? "on the way" : "there" );
    return;
  }

  logg( "OperatorUi: long press -> Hold%s", settling ? " (no more feet put down)" : "" );
  robot->requestMovingMode( RobotMovingMode::HOLD );

  shown_status = -1;
}

// ------------------------------------------------------------------------------------------------- drawing

int OperatorUI::currentStatus() const
{
  if ( status_override[0] )                return STATUS_OVERRIDE;
  if ( !robot )                            return STATUS_SWITCHING;
  if ( robot->drivesReleased() )           return STATUS_RELEASED;
  if ( robot->isFaulted() )                return robot->isLanding() ? STATUS_FAULT_LANDING : STATUS_FAULT;
  if ( robot->isLyingDown() )              return robot->isLanding() ? STATUS_LYING_DOWN    : STATUS_DOWN;
  if ( robot->isFinishingSteps() )         return STATUS_FINISHING;
  if ( robot->isChangingMode() )           return STATUS_SWITCHING;
  if ( robot->operatorPrompt()[0] )        return STATUS_PROMPT;
  if ( robot->holdOnlyReason()[0] )        return STATUS_HOLD_ONLY;
  return STATUS_OK;
}

void OperatorUI::update( u32 now_ms )
{
  if ( now_ms - last_buttons_ms >= BUTTONS_POLL_MS )
  {
    last_buttons_ms = now_ms;
    buttons.update();
  }

  // Stopped and down: the menu becomes the stopped one (and back, in the simulator's reset()). The cursor starts at its first item.
  const bool stopped_menu = usesStoppedMenu();
  if ( stopped_menu != stopped_menu_shown )
  {
    stopped_menu_shown = stopped_menu;
    stopped_menu_index = 0;
    desired_dirty      = true;
  }

  if ( drawing_paused )
    return;

  if ( now_ms - last_draw_ms < MIN_DRAW_INTERVAL_MS )
    return;

  if ( full_redraw_pending )
  {
    // Back from another screen: the background and every piece again. One slow draw (the whole screen), then the pieces as usual.
    full_redraw_pending = false;
    screen.redraw( true );

    shown_status        = -1;
    shown_mode_key      = -1;
    desired_dirty       = true;
    shown_error_total   = errors.totalCount() + 1; // anything but the real count: the counter and the lines are drawn again
    error_lines_pending = 0;

    last_draw_ms = now_ms;
    return;
  }

  if ( drawOnePiece() )
    last_draw_ms = now_ms;
}

// The order is the priority: a fault first, the errors last (they can come in bursts).
bool OperatorUI::drawOnePiece()
{
  // 1. status line. While switching, the target is part of the state: a retarget mid-way must show up too.
  const int status = currentStatus();
  const bool targeted = ( status == STATUS_SWITCHING || status == STATUS_FINISHING ) && robot;
  // A prompt is redrawn when its text changes (the zero calibration's progress, a few times a minute).
  const int status_key = targeted                  ? 1000 * status + itemKey( robot->requestedMode(), robot->requestedGait() )
                       : status == STATUS_PROMPT  ? 1000 * status + robot->operatorPromptVersion() % 1000
                       : status;
  if ( status_key != shown_status )
  {
    // The line has room for STATUS_CHARS characters: the leg's initials instead of its name, and the short causes of RobotDog::fail().
    // Whatever is longer all the same is cut at the end of the line (below), not left to the display to deal with.
    char s[128];
    char target[32] = "";
    char leg[4] = "";
    if ( targeted )
      itemLabel( robot->requestedMode(), robot->requestedGait(), target, sizeof(target) );
    if ( status == STATUS_FAULT || status == STATUS_FAULT_LANDING )
      legInitials( robot->lastErrorLeg(), leg, sizeof(leg) );

    MyColor color = STATUS_OK_COLOR;

    switch ( status )
    {
    case STATUS_OVERRIDE:
      snprintf( s, sizeof(s), "%s", status_override );
      color = STATUS_FAULT_COLOR;
      break;
    case STATUS_FAULT_LANDING:
      // The drives are still on and the legs are moving: the cause can wait the few seconds (it is in the error lines already).
      snprintf( s, sizeof(s), "FAULT%s%s - lowering...", leg[0] ? " " : "", leg );
      color = STATUS_FAULT_COLOR;
      break;
    case STATUS_FAULT:
      snprintf( s, sizeof(s), "FAULT%s%s %s", leg[0] ? " " : "", leg, robot->lastErrorWhat() );
      color = STATUS_FAULT_COLOR;
      break;
    case STATUS_LYING_DOWN:
      snprintf( s, sizeof(s), "lying down (%s)...", robot->lieDownReason() );
      color = STATUS_BUSY_COLOR;
      break;
    case STATUS_DOWN:
      snprintf( s, sizeof(s), "DOWN: drives off (%s)", robot->lieDownReason() );
      color = STATUS_OK_COLOR;
      break;
    case STATUS_RELEASED:
      // The cause of the stop is in the error lines; this says what the STM32 does now: nothing to the drives.
      snprintf( s, sizeof(s), "RELEASED: drives free (USB)" );
      color = STATUS_BUSY_COLOR;
      break;
    case STATUS_HOLD_ONLY:
      snprintf( s, sizeof(s), "HOLD ONLY: %s", robot->holdOnlyReason() );
      color = STATUS_BUSY_COLOR;
      break;
    case STATUS_PROMPT:
      snprintf( s, sizeof(s), "%s", robot->operatorPrompt() );
      color = STATUS_BUSY_COLOR;
      break;
    case STATUS_FINISHING:
      snprintf( s, sizeof(s), "last steps -> %s", target );
      color = STATUS_BUSY_COLOR;
      break;
    case STATUS_SWITCHING:
      if ( robot )
        snprintf( s, sizeof(s), "-> %s ...", target );
      else
        snprintf( s, sizeof(s), "starting..." );
      color = STATUS_BUSY_COLOR;
      break;
    default:
      snprintf( s, sizeof(s), "OK" );
      break;
    }

    s[ UiController::STATUS_CHARS ] = '\0';
    screen.redrawStatus( s, color );

    shown_status = status_key;
    return true;
  }

  // 2. current mode
  if ( robot )
  {
    const int key = itemKey( robot->movingMode(), robot->gaitType() );
    if ( key != shown_mode_key )
  {
      shown_mode_key = key;

      char s[32];
      itemLabel( robot->movingMode(), robot->gaitType(), s, sizeof(s) );
      screen.redrawCurrentMode( s );
    return true;
  }
  }

  // 3. the item OK would switch to
  if ( desired_dirty && activeMenuSize() > 0 )
  {
    desired_dirty = false;

    char s[32];
    menuLabel( activeMenuItem(), s, sizeof(s) );
    screen.redrawDesiredMode( s );
    return true;
  }

  // 4. errors: the counter first, then the lines one by one (newest on top)
  const u32 total = errors.totalCount();
  if ( total != shown_error_total )
  {
    shown_error_total   = total;
    error_lines_pending = UiController::ERROR_LINES;
    screen.redrawErrorCount( total );
    return true;
  }

  if ( error_lines_pending > 0 )
  {
    const int line = UiController::ERROR_LINES - error_lines_pending;
    --error_lines_pending;

    char s[ErrorLog::LINE_LEN];
    errors.copyLine( line, s, sizeof(s) );
    screen.redrawErrorLine( line, s );
    return true;
  }

  return false;
}
