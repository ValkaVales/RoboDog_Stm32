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
  STATUS_FAULT     = 2,
  STATUS_OVERRIDE  = 3,
  STATUS_FINISHING = 4,
};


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
      if ( itemKey( menu[i].mode, menu[i].gait ) == itemKey( robot->movingMode(), robot->gaitType() ) )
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

// ------------------------------------------------------------------------------------------------- buttons

void OperatorUI::onLeft_ButtonPressed()
{
  if ( menu_size == 0 )
    return;

  menu_index = ( menu_index + menu_size - 1 ) % menu_size;
  desired_dirty = true;
}

void OperatorUI::onRight_ButtonPressed()
{
  if ( menu_size == 0 )
    return;

  menu_index = ( menu_index + 1 ) % menu_size;
  desired_dirty = true;
}

void OperatorUI::onOk_ButtonPressed()
{
  if ( !robot || menu_size == 0 )
    return;

  AppMenuItem const& item = menu[ menu_index ];

  char label[32];
  itemLabel( item.mode, item.gait, label, sizeof(label) );
  logg( "OperatorUi: OK -> %s", label );

  // Refused when faulted; the reason is already on the screen.
  if ( item.mode == RobotMovingMode::PHASE_BASED_PARAMETRIC )
    robot->requestGait( item.gait );
  else
    robot->requestMovingMode( item.mode );

  shown_status = -1;
}

// ------------------------------------------------------------------------------------------------- drawing

int OperatorUI::currentStatus() const
{
  if ( status_override[0] )                return STATUS_OVERRIDE;
  if ( !robot )                            return STATUS_SWITCHING;
  if ( robot->isFaulted() )                return STATUS_FAULT;
  if ( robot->isFinishingSteps() )         return STATUS_FINISHING;
  if ( robot->isChangingMode() )           return STATUS_SWITCHING;
  return STATUS_OK;
}

void OperatorUI::update( u32 now_ms )
{
  if ( now_ms - last_buttons_ms >= BUTTONS_POLL_MS )
  {
    last_buttons_ms = now_ms;
    buttons.update();
  }

  if ( now_ms - last_draw_ms < MIN_DRAW_INTERVAL_MS )
    return;

  if ( drawOnePiece() )
    last_draw_ms = now_ms;
}

// The order is the priority: a fault first, the errors last (they can come in bursts).
bool OperatorUI::drawOnePiece()
{
  // 1. status line. While switching, the target is part of the state: a retarget mid-way must show up too.
  const int status = currentStatus();
  const bool targeted = ( status == STATUS_SWITCHING || status == STATUS_FINISHING ) && robot;
  const int status_key = targeted ? 1000 * status + itemKey( robot->requestedMode(), robot->requestedGait() ) : status;
  if ( status_key != shown_status )
  {
    char s[128];
    char target[32];
    if ( targeted )
      itemLabel( robot->requestedMode(), robot->requestedGait(), target, sizeof(target) );

    switch ( status )
    {
    case STATUS_OVERRIDE:
      screen.redrawStatus( status_override, STATUS_FAULT_COLOR );
      break;
    case STATUS_FAULT:
      snprintf( s, sizeof(s), "FAULT: %s", robot->lastError() );
      screen.redrawStatus( s, STATUS_FAULT_COLOR );
      break;
    case STATUS_FINISHING:
      snprintf( s, sizeof(s), "last steps -> %s", target );
      screen.redrawStatus( s, STATUS_BUSY_COLOR );
      break;
    case STATUS_SWITCHING:
      if ( robot )
        snprintf( s, sizeof(s), "-> %s ...", target );
      else
        snprintf( s, sizeof(s), "starting..." );
      screen.redrawStatus( s, STATUS_BUSY_COLOR );
      break;
    default:
      screen.redrawStatus( "OK", STATUS_OK_COLOR );
      break;
    }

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
  if ( desired_dirty && menu_size > 0 )
  {
    desired_dirty = false;

    char s[32];
    itemLabel( menu[ menu_index ].mode, menu[ menu_index ].gait, s, sizeof(s) );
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
