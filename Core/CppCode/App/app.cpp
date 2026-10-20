#include "main.h"
#include "app.h"
#include "../Config/pin_config.h"
#include "Dbg/dbg.h"
#include "Timer/cur_time.h"
#include "Timer/delta_timer.h"
#include <stdio.h>


App::App(
    SPI_HandleTypeDef * hspi_lcd,
    SPI_HandleTypeDef * hspi_mt6701,
    FDCAN_HandleTypeDef * hfdcan_motors_forward,
    FDCAN_HandleTypeDef * hfdcan_motors_backward
    )
  : prev_t  ( 0UL )

  , spi_ports_lcd (
      SPI1_DC_PORT,    SPI1_DC_PIN,
      LCD_RESET_PORT,  LCD_RESET_PIN,
      LCD_CS_PORT,     LCD_CS_PIN
      )

  , lcd (
      hspi_lcd,
      spi_ports_lcd,
      LcdAndTouch::LCD_ST7789_240x320,
      ScreenOrientation::LANDSCAPE_2
      )
  , gr( lcd )

  , spi_ports_mt6701 (
      NULL, 0,
      NULL, 0,
      MT6701_CS_PORT, MT6701_CS_PIN
      )
  , mt6701( hspi_mt6701, spi_ports_mt6701 )

  , can_motors_forward  ( *hfdcan_motors_forward , 1 )
  , can_motors_backward ( *hfdcan_motors_backward, 0 )

#ifdef ONE_MOTOR_TEST
  , one_motor_test ( nullptr )
#endif

#ifdef THREE_MOTORS_TEST
  , three_motors_test ( nullptr )
#endif

#ifdef TWO_LEGS_TEST
  , two_legs_test ( nullptr )
#endif

  , robot ( nullptr )
{
  makeRobotDog();
}

App::~App()
{
  delete robot;

#ifdef TWO_LEGS_TEST
  delete two_legs_test;
#endif

#ifdef THREE_MOTORS_TEST
  delete three_motors_test;
#endif

#ifdef ONE_MOTOR_TEST
  delete one_motor_test;
#endif
}

void App::makeRobotDog()
{
  RobotDogSetup setup;

  // front-left
  setup.leg_fl.can            = &can_motors_forward;
  setup.leg_fl.motor0_node_id = 0;
  setup.leg_fl.motor1_node_id = 2;
  setup.leg_fl.motor2_node_id = 3;
  setup.leg_fl.motor0_angle_addon_deg =   4.0f;
  setup.leg_fl.motor1_angle_addon_deg = -34.0f;
  setup.leg_fl.motor2_angle_addon_deg =  14.0f;

  // front-right
  setup.leg_fr.can            = &can_motors_forward;
  setup.leg_fr.motor0_node_id = 1;
  setup.leg_fr.motor1_node_id = 4;
  setup.leg_fr.motor2_node_id = 5;
  setup.leg_fr.motor0_angle_addon_deg =   4.0f;
  setup.leg_fr.motor1_angle_addon_deg = -34.0f;
  setup.leg_fr.motor2_angle_addon_deg =  14.0f;

  // rear-left
  setup.leg_rl.can            = &can_motors_backward;
  setup.leg_rl.motor0_node_id = 0;
  setup.leg_rl.motor1_node_id = 2;
  setup.leg_rl.motor2_node_id = 3;
  setup.leg_rl.motor0_angle_addon_deg =   4.0f;
  setup.leg_rl.motor1_angle_addon_deg = -34.0f;
  setup.leg_rl.motor2_angle_addon_deg =  14.0f;

  // rear-right
  setup.leg_rr.can            = &can_motors_backward;
  setup.leg_rr.motor0_node_id = 1;
  setup.leg_rr.motor1_node_id = 4;
  setup.leg_rr.motor2_node_id = 5;
  setup.leg_rr.motor0_angle_addon_deg =   4.0f;
  setup.leg_rr.motor1_angle_addon_deg = -34.0f;
  setup.leg_rr.motor2_angle_addon_deg =  14.0f;

  //
  robot = new RobotDog(
      setup,
      robot_dog_config,
      //RobotMovingMode::PHASE_BASED_PARAMETRIC
      //RobotMovingMode::GOAL_POINTS
      RobotMovingMode::SIMPLE_JUMPING
      );

#ifdef ONE_MOTOR_TEST
  one_motor_test    = new OneMotorTest   ( can_motors_forward, 2, robot_dog_config );
#endif

#ifdef THREE_MOTORS_TEST
  three_motors_test = new ThreeMotorsTest( can_motors_forward, 1, 2, 3, robot_dog_config );
#endif

#ifdef TWO_LEGS_TEST
  //two_legs_test = new TwoLegsTest( can_motors_forward,  0, 2, 3,  1, 4, 5,  robot_dog_config );
  two_legs_test = new TwoLegsTest( can_motors_backward,  0, 2, 3,  1, 4, 5,  robot_dog_config );
#endif
}

#define FLUSH_FULL_SCREEN_BUFFER \
  do \
  { \
    gr.flushBufferUsingDMA(); \
    gr.waitForPreviousDMA(); \
  } while ( !gr.isEntireScreen_transmittedToDMA() );

#define USE_MY_TIM3

void App::run()
{
  logg( "App::run()" );

  //u32 was_t = curMicrosecond();
#ifdef USE_GRAPHICS_TESTS
  gr.runAllSpeedTests();
#endif

#ifdef USE_SCREEN_BUFFERING
  gr.fillScreen( COLOR_BLUE, true );
  TextAttr attr;
  attr.bk_color = COLOR_BLUE;
  attr.color = COLOR_WHITE;
  attr.origin_x = 10;
  attr.origin_y = 10;
  attr.font = &font_16x26;

  gr.drawString( attr, "ZygoBot 0.0.1", true, 1 );

  attr.origin_y = 50;
  char const *s = nullptr;
  switch ( robot->movingMode() )
  {
  case RobotMovingMode::GOAL_POINTS           : s = "GOAL POINTS"           ; break;
  case RobotMovingMode::PHASE_BASED_PARAMETRIC: s = "Phase-based Parametric"; break;
  case RobotMovingMode::SIMPLE_JUMPING        : s = "Jumping test"          ; break;
  default:
    logErr( "Unknown moving mode %d", robot->movingMode() );
    break;
  }
  gr.drawString( attr, s, true, 1 );
  FLUSH_FULL_SCREEN_BUFFER
  //gr.flushBufferUsingDMA();
#else
  u32 t01 = HAL_GetTick();
  gr.fillScreen( COLOR_RED, false );
  u32 t02 = HAL_GetTick();
  u32 dt0 = t02 - t01;
  logg( "fillScreeen without buffering:             dt %lu ms", dt0 );
  HAL_Delay( 1000 );

  gr.fillScreen( COLOR_BLUE, false );
#endif

  //while ( true ) {}

  if ( !can_motors_forward.start_acceptAll() )
  {
    logErr( "FDCAN (forward motors) start failed" );
    while ( true ) {}
  }

  if ( !can_motors_backward.start_acceptAll() )
  {
    logErr( "FDCAN (backward motors) start failed" );
    while ( true ) {}
  }

#ifdef ONE_MOTOR_TEST
  one_motor_test->runTests0_zeroPosition();
#endif

#ifdef THREE_MOTORS_TEST
  three_motors_test->runTests0_zeroPosition();
  //three_motors_test->runTests();
  //three_motors_test->runTests2();
#endif

#ifdef TWO_LEGS_TEST
  //two_legs_test->runTests0_zeroPosition( true );
  two_legs_test->runTests( true );
#endif

  if ( !robot->init() )
  {
    DOG_LOG_ERR( "App: robot NOT initialized - entering FAULT loop" );
    robot->disarmAllLegs();

    u32 last_log_t = 0;
    while ( true )
    {
      can_motors_forward .checkCanHealth( 200 );
      can_motors_backward.checkCanHealth( 200 );

      const u32 now = HAL_GetTick();
      if ( now - last_log_t >= 2000 )
      {
        last_log_t = now;
        DOG_LOG_ERR( "FAULT: robot disarmed. Fix the cause and power-cycle." );
      }

      HAL_Delay( 10 );
      //HAL_IWDG_Refresh( &hiwdg );  // if the watchdog is on
    }
  }

  // Main cycle

#ifdef USE_MY_TIM3
  constexpr u32 MIN_DT_US =  2'000;  //  2 ms
  constexpr u32 MAX_DT_US = 20'000;  // 20 ms
  constexpr Real US_TO_SEC = Real(1.0e-6);

  u32 prev_time_us = curMicrosecond();
#else
  constexpr Real MIN_DT = Real(0.001);
  constexpr Real MAX_DT = Real(0.020);

  DeltaTimer loop_timer;
#endif

  while ( true )
  {
#ifdef USE_MY_TIM3
    u32 current_time_us;
    u32 elapsed_us;

    do
    {
      current_time_us = curMicrosecond();
      elapsed_us      = current_time_us - prev_time_us;

      __NOP();
    } while ( elapsed_us < MIN_DT_US );

    prev_time_us = current_time_us;
    if ( elapsed_us > MAX_DT_US )
    {
      logErr( "Main Cycle, too big DT: %lu", elapsed_us );
      elapsed_us = MAX_DT_US;
    }

    const Real dt = Real(elapsed_us) * US_TO_SEC;
#else
    while ( loop_timer.elapsedSec() < MIN_DT )
    {
      __NOP();
    }

    Real dt = loop_timer.restartSec();

    if ( dt > MAX_DT )
    {
      //reportControlLoopOverrun( dt );
      logErr( "Main Cycle, too big DT: %0.7f", dt );
      dt = MAX_DT;
    }
#endif

    robot->updateController( dt );


    //!!gr.fillScreen( COLOR_BLUE, true );
/*
    float angle = mt6701.readAngle() * PI / 180.0f;

    u16 x1 = x0 + arrow_len * sin( angle );
    u16 y1 = y0 + arrow_len * cos( angle );

    //gr.fillRect( x0, y0, x1, y1, COLOR_GREEN, true );
    gr.drawLine( x0, y0, x1, y1, COLOR_YELLOW, true );

    TextAttr attr;
    attr.bk_color = COLOR_BLUE;
    attr.color = COLOR_WHITE;
    attr.origin_x = 10;
    attr.origin_y = 10;
    attr.font = &font_16x26;

    snprintf( buf, 200, "Angle %5.2f", angle );
    gr.drawString( attr, buf, true, 1 );
*/
#ifdef USE_SCREEN_BUFFERING
    //!!gr.waitForPreviousDMA();
    //!!gr.flushBufferUsingDMA();
#endif

    //gr.flushEntireScreenUsingDMA();

    //u32 cur_t = curMicrosecond();
    //u32 dti = cur_t - was_t;

    //was_t = cur_t;
    //float dt = dti / 1000000.0f;
  }
}

