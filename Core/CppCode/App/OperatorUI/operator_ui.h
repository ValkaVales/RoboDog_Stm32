#pragma once

#include <App/OperatorUI/error_log.h>
#include "UI/ui_controller.h"
#include "../PhysicalUi/physical_ui.h"
#include "RobotDog/robot_dog.h"


// Screen + buttons. Runs from the control loop, so it must never hold it up:
//   - the buttons only change state and mark what has to be redrawn;
//   - update() draws AT MOST ONE small piece per call (one text line, a few ms of SPI) and at most every MIN_DRAW_INTERVAL_MS.
// The old app drew from inside the button callbacks, and the init-failure screen cleared all 320 x 240 pixels for every message.
//
// Left / Right step through the menu (APP_MENU_ITEMS), OK asks the robot to switch (RobotDog::requestMovingMode() / requestGait())
// or to lie down (RobotDog::requestLieDown()). Any two buttons together: lie down at once, whatever the menu shows.
// The status line shows OK / finishing steps / switching / the mode's prompt / HOLD only / lying down / FAULT with the leg and the cause;
// below it - the newest error lines from logErr().
enum class AppMenuAction : u8
{
  SWITCH_MODE = 0, // what an item written as { mode, gait } gets
  LIE_DOWN,
  // The menu once the robot is stopped and down (APP_STOPPED_MENU_ITEMS): nothing can be started then, only the drives handed over.
  RELEASE_DRIVES,    // RobotDog::releaseDrives(): the STM32 stops talking to the drives - free for odrivetool over USB
  KEEP_DRIVES_IDLE,  // RobotDog::keepDrivesIdle(): back to watching them, IDLE at once
};

struct AppMenuItem
{
  RobotMovingMode mode;
  DogGaitType     gait; // only for PHASE_BASED_PARAMETRIC
  AppMenuAction   action;
};

class OperatorUI : public PhysUiCallback
{
private:
  static const u32 BUTTONS_POLL_MS      = 20;
  static const u32 MIN_DRAW_INTERVAL_MS = 30;
  static const int MAX_MENU_ITEMS       = 12;

  UiController& screen;
  PhysicalUi    buttons;
  ErrorLog      errors;

  RobotDog* robot = nullptr; // nullptr before the robot exists and while init() runs

  AppMenuItem menu[MAX_MENU_ITEMS];
  int  menu_size  = 0;
  int  menu_index = 0;

  // Once the robot is stopped and down (robot->isStopped() && !isLanding()) Left / Right / OK work on this one instead.
  AppMenuItem stopped_menu[MAX_MENU_ITEMS];
  int  stopped_menu_size  = 0;
  int  stopped_menu_index = 0;
  bool stopped_menu_shown = false;

  // What is on the screen now - redraw only what differs.
  int             shown_mode_key      = -1; // itemKey() of the current mode, -1 = nothing yet
  bool            desired_dirty       = true;
  int             shown_status        = -1;
  u32             shown_error_total   = 0;
  int             error_lines_pending = 0; // lines still to repaint after the error count changed

  char status_override[40] = "";   // a fixed message (start-up, init failure) instead of the robot's state

  bool stop_request = false;       // two buttons were held together (see takeStopRequest())

  bool drawing_paused      = false; // another screen owns the display (the start-up's, UI/init_screen.h) - see pauseDrawing()
  bool full_redraw_pending = false; // ... and has just given it back: everything is drawn again

  u32 last_buttons_ms = 0;
  u32 last_draw_ms    = 0;

public:
  explicit OperatorUI( UiController& screen );

  // Routes logErr() into the error panel. Call once, as early as possible.
  void begin();

  // The robot exists and init() has run (successfully or not).
  void attachRobot( RobotDog* robot );

  // A fixed status line, e.g. "init FAILED" or "halted after init"; "" returns to the robot's own state.
  void setStatusOverride( char const* text );

  // true: draws nothing (the buttons still work) - another screen is on the display. false: the whole operator screen is drawn again.
  // While paused, Left / Right / OK only bring this screen back (the press does nothing else); two buttons and the long press
  // bring it back AND do what they always do.
  void pauseDrawing( bool pause );
  bool isDrawingPaused() const { return drawing_paused; } // ... and still is: no button has brought this screen back yet

  void pushError( char const* text ) { errors.push( text ); }

  // From the main loop, every tick: polls the buttons, draws at most one piece.
  void update( u32 now_ms );

  // True once after any two buttons were held together. With a robot attached that already makes it lie down;
  // this is for code that runs while no robot is attached and moves the legs itself (the bench sweep): it must stop by itself.
  bool takeStopRequest() { const bool r = stop_request; stop_request = false; return r; }

  // PhysUiCallback
  virtual void onLeft_ButtonPressed () override;
  virtual void onRight_ButtonPressed() override;
  virtual void onOk_ButtonPressed   () override;
  virtual void onStop_ButtonsPressed() override;
  virtual void onLong_ButtonHeld    () override;

private:
  bool drawOnePiece();
  int  currentStatus() const; // a StatusKind (operator_ui.cpp)

  // The menu Left / Right / OK work on now: the normal one, or the stopped one (see stopped_menu).
  bool         usesStoppedMenu() const;
  int          activeMenuSize() const { return usesStoppedMenu() ? stopped_menu_size : menu_size; }
  int&         activeMenuIndex()      { return usesStoppedMenu() ? stopped_menu_index : menu_index; }
  AppMenuItem const& activeMenuItem() const;

  static void menuLabel( AppMenuItem const& item, char* out, int out_size );

  // "Hold", "Slow Squat", "Gait march"...
  static void itemLabel( RobotMovingMode mode, DogGaitType gait, char* out, int out_size );
  static int  itemKey  ( RobotMovingMode mode, DogGaitType gait ); // one int per menu item, the gait counts only for the gait mode
};
