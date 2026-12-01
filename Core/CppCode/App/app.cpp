#include "main.h"
#include "app.h"
#include "app_config.h"
#include "robot_wiring.h"
#include "control_loop_timer.h"
#include "Diagnostics/telemetry.h"
#include "Guards/battery_guard.h"
#include "Guards/motor_load_guard.h"
#include "Diagnostics/bench_tests.h"
#include "../Config/pin_config.h"
#include "Dbg/dbg.h"


// robot_wiring.cpp says how every leg is connected; app_config.h - which of them are there.
static RobotDogSetup wiringOfEnabledLegs( MyCan& can_front, MyCan& can_rear )
{
  RobotDogSetup setup = makeRobotWiring( can_front, can_rear );

  setup.leg_fl.enabled = APP_LEG_FL_ENABLED;
  setup.leg_fr.enabled = APP_LEG_FR_ENABLED;
  setup.leg_rl.enabled = APP_LEG_RL_ENABLED;
  setup.leg_rr.enabled = APP_LEG_RR_ENABLED;

  return setup;
}


App::App(
    SPI_HandleTypeDef * hspi_lcd,
    SPI_HandleTypeDef * hspi_mt6701,
    FDCAN_HandleTypeDef * hfdcan_motors_forward,
    FDCAN_HandleTypeDef * hfdcan_motors_backward
    )
  : spi_ports_lcd (
      SPI1_DC_PORT,    SPI1_DC_PIN,
      LCD_RESET_PORT,  LCD_RESET_PIN,
      LCD_CS_PORT,     LCD_CS_PIN
      )
  , lcd ( hspi_lcd, spi_ports_lcd, LcdAndTouch::LCD_ST7789_240x320, ScreenOrientation::LANDSCAPE_2 )
  , gr  ( lcd )

  , screen ( gr, false )
  , operator_ui     ( screen )
  , init_screen     ( gr )
  , zero_screen     ( gr )

  , spi_ports_mt6701 ( NULL, 0, NULL, 0, MT6701_CS_PORT, MT6701_CS_PIN )
  , mt6701 ( hspi_mt6701, spi_ports_mt6701 )

  , can_motors_front ( *hfdcan_motors_forward , 0 )
  , can_motors_rear  ( *hfdcan_motors_backward, 1 )
{
  // Errors from here on reach the screen too (once it is drawn).
  operator_ui.begin();

  robot = new RobotDog( wiringOfEnabledLegs( can_motors_front, can_motors_rear ), robot_dog_config, APP_INITIAL_MODE );
}

App::~App()
{
  delete robot;
}

// ------------------------------------------------------------------------------------------------- start-up

void App::run()
{
  logg( "App::run()" );

  screen.redraw( true );

  if ( !startCan() )
    haltWithMessage( "CAN start FAILED" );

  if ( !runBenchTestsBeforeRobot( can_motors_front, can_motors_rear, gr, robot_dog_config ) )
    haltWithMessage( "bench test - no robot start" );

  // The start-up on its own screen: the robot from above, its twelve drives in colour - which one is being started, which are fine,
  // which one failed (UI/init_screen.h). init() blocks for several seconds and reports to it drive by drive.
  operator_ui.pauseDrawing( true );
  init_screen.begin();
  robot->setInitProgress( &init_screen );

  const bool init_ok = robot->init();

  robot->setInitProgress( nullptr );
  operator_ui.setStatusOverride( "" );

  // Started: the operator screen comes back at once. Failed: the start-up screen stays, with the drive in red,
  // until any button brings the operator screen (the error list) back.
  if ( init_ok )
    operator_ui.pauseDrawing( false );

  // The robot is not attached to the screen yet: while a bench test moves the legs, the menu must not be able to start a mode.
  const bool bench_ok = init_ok && runBenchTestsAfterInit( *robot, operator_ui );

  operator_ui.attachRobot( robot );

  if ( !init_ok )
  {
    DOG_LOG_ERR( "App: robot NOT initialized - entering FAULT loop" );
    faultLoop();
  }

  if ( !bench_ok )
  {
    DOG_LOG_ERR( "App: stopped by a bench test - entering FAULT loop" );
    faultLoop();
  }

#if APP_HALT_AFTER_INIT
  robot->disarmAllLegs();
  logg( "App: APP_HALT_AFTER_INIT - every drive disarmed, take the dumps now" );
  haltWithMessage( "halted after init (dumps)" );
#endif

  runControlLoop();
}

bool App::startCan()
{
  if ( !can_motors_front.start_acceptAll() )
  {
    logErr( "FDCAN (front motors) start failed" );
    return false;
  }

  if ( !can_motors_rear.start_acceptAll() )
  {
    logErr( "FDCAN (rear motors) start failed" );
    return false;
  }

  return true;
}

// ------------------------------------------------------------------------------------------------- main loop

void App::runControlLoop()
{
  BatteryGuard   battery   ( *robot );
  MotorLoadGuard motor_load( *robot );
  battery.begin();
  motor_load.begin();

  Telemetry telemetry( *robot, can_motors_front, can_motors_rear, battery, motor_load );
  telemetry.begin();

  ControlLoopTimer timer;
  timer.restart();

  while ( true )
  {
    u32 raw_loop_us = 0;
    const Real dt = timer.waitNextTick( raw_loop_us );

    // A bus that went bus-off stays off until software lets it back (one register read per bus when all is well).
    can_motors_front.recoverFromBusOff();
    can_motors_rear .recoverFromBusOff();

    // Control first: everything below only reads what it has just sent.
    // After a stop (a fault, a lie down) this returns false every tick: it lowers the body if it still can, then keeps repeating IDLE
    // to any drive that has not confirmed it (RobotDog::serviceFault()); the screen shows why, the logs keep going.
    robot->updateController( dt );

    // The guards: what they ask the robot for (HOLD only, lie down) takes effect in the next tick.
    // Drives released for USB work (RobotDog::releaseDrives()): the guards' requests stop too - and there is nothing left to guard,
    // the robot is down. The battery is not watched meanwhile.
    const u32 now_ms = HAL_GetTick();
    if ( !robot->drivesReleased() )
    {
      motor_load.update( now_ms ); // also the one Iq request of this tick
      battery   .update( now_ms );
    }

    telemetry.onTick( raw_loop_us );
    operator_ui.update( HAL_GetTick() );
    updateZeroCalScreen( HAL_GetTick() );
  }
}

void App::updateZeroCalScreen( u32 now_ms )
{
  // New results: their table over the operator screen. Any button brings that back (OperatorUI::pauseDrawing()), and the table stops.
  const int version = robot->zeroCalibration().resultsVersion();
  if ( version != shown_zero_results )
  {
    shown_zero_results = version;
    operator_ui.pauseDrawing( true );
    zero_screen.begin( robot->zeroCalibration() );
  }

  if ( !zero_screen.isDrawing() )
    return;

  if ( operator_ui.isDrawingPaused() )
    zero_screen.update( now_ms );
  else
    zero_screen.stop();
}

// ------------------------------------------------------------------------------------------------- dead ends

void App::haltWithMessage( char const* status )
{
  operator_ui.setStatusOverride( status );

  while ( true )
    operator_ui.update( HAL_GetTick() ); // keeps drawing the errors; the buttons cannot start anything without a robot loop
}

// The drives are limp here (IDLE): the legs can be turned by hand. Every second the log (UART) gets every drive's angle - own and joint -
// and every 4 s the range each joint has shown since (followed every 20 ms): turn a shin from stop to stop, set it to where zero
// should be, and read it off. Every 4 s also the DRIVE DATA table: what the drives themselves report (raw encoder frame, heartbeat,
// bus voltage, error registers) - read-only requests, 300 ms before the table.
void App::faultLoop()
{
  robot->disarmAllLegs();

  u32 last_health_ms = HAL_GetTick();
  u32 last_angles_ms = last_health_ms;
  u32 last_track_ms  = last_health_ms;

  // The first table right away (well, in 300 ms), then every 4 s with the rest.
  robot->requestDriveDiagnostics();
  u32  diag_requested_ms = last_health_ms;
  bool diag_pending      = true;

  while ( true )
  {
    const u32 now = HAL_GetTick();

    // The IDLE request above went out once. Keep the buses alive and repeat it until every drive confirms.
    can_motors_front.recoverFromBusOff();
    can_motors_rear .recoverFromBusOff();
    robot->serviceFault();

    if ( now - last_track_ms >= 20 )
    {
      last_track_ms = now;
      robot->trackDriveAngles();
    }

    if ( now - last_angles_ms >= 1000 )
    {
      last_angles_ms = now;
      robot->logDriveAnglesTable();
    }

    if ( diag_pending && now - diag_requested_ms >= 300 )
    {
      diag_pending = false;
      robot->logDriveDiagnostics();
    }

    if ( now - last_health_ms >= 4000 )
    {
      last_health_ms = now;
      robot->logDriveAngleRanges();
      robot->requestDriveDiagnostics();
      diag_requested_ms = now;
      diag_pending      = true;
      // logg, not an error: the cause is already in the error panel, a repeat every 4 s would push it out.
      logg( "FAULT: robot disarmed (%s). Fix the cause and power-cycle.", robot->lastError() );
      can_motors_front.checkCanHealth( 200 );
      can_motors_rear .checkCanHealth( 200 );
    }

    operator_ui.update( now );
  }
}
