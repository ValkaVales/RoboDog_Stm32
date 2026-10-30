#include "main.h"
#include "app.h"
#include "../Config/pin_config.h"
#include "Dbg/dbg.h"
#include "Timer/cur_time.h"
#include "Timer/delta_timer.h"
#include <stdio.h>


extern "C" volatile uint32_t rx_frames_by_bus[2];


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

  , ui ( gr, false )
  , phys_ui ( *this )
  , dbg_screen_logger( gr )
  , should_be_redrawn ( false )

  , spi_ports_mt6701 (
      NULL, 0,
      NULL, 0,
      MT6701_CS_PORT, MT6701_CS_PIN
      )
  , mt6701( hspi_mt6701, spi_ports_mt6701 )

  , can_motors_forward  ( *hfdcan_motors_forward , 0 )
  , can_motors_backward ( *hfdcan_motors_backward, 1 )

  , desired_mode ( RobotMovingMode::HOLD )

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
  g_dbg_screen_logger = &dbg_screen_logger;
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
  setup.leg_fl.motor0_angle_addon_deg =  12.0f;
  setup.leg_fl.motor1_angle_addon_deg =  35.0f;
  setup.leg_fl.motor2_angle_addon_deg =  10.0f;
  setup.leg_fl.motor0_inverted = false;
  setup.leg_fl.motor1_inverted = true;
  setup.leg_fl.motor2_inverted = false;

  // front-right
  setup.leg_fr.can            = &can_motors_forward;
  setup.leg_fr.motor0_node_id = 1;
  setup.leg_fr.motor1_node_id = 4;
  setup.leg_fr.motor2_node_id = 5;
  setup.leg_fr.motor0_angle_addon_deg = -12.0f;
  setup.leg_fr.motor1_angle_addon_deg = -11.0f;
  setup.leg_fr.motor2_angle_addon_deg =   1.0f;
  setup.leg_fr.motor0_inverted = false;
  setup.leg_fr.motor1_inverted = true;
  setup.leg_fr.motor2_inverted = false;

  // rear-left
  setup.leg_rl.can            = &can_motors_backward;
  setup.leg_rl.motor0_node_id = 1;
  setup.leg_rl.motor1_node_id = 2;
  setup.leg_rl.motor2_node_id = 3;
  setup.leg_rl.motor0_angle_addon_deg =  18.0f;
  setup.leg_rl.motor1_angle_addon_deg = -22.0f;
  setup.leg_rl.motor2_angle_addon_deg = -26.0f;
  setup.leg_rl.motor0_inverted = true;
  setup.leg_rl.motor1_inverted = false;
  setup.leg_rl.motor2_inverted = true;

  // rear-right
  setup.leg_rr.can            = &can_motors_backward;
  setup.leg_rr.motor0_node_id = 0;
  setup.leg_rr.motor1_node_id = 4;
  setup.leg_rr.motor2_node_id = 5;
  setup.leg_rr.motor0_angle_addon_deg =  14.0f;
  setup.leg_rr.motor1_angle_addon_deg =  13.0f;
  setup.leg_rr.motor2_angle_addon_deg =  -2.0f;
  setup.leg_rr.motor0_inverted = true;
  setup.leg_rr.motor1_inverted = false;
  setup.leg_rr.motor2_inverted = true;

  //
  robot = new RobotDog(
      setup,
      robot_dog_config,
      //RobotMovingMode::PHASE_BASED_PARAMETRIC
      //RobotMovingMode::GOAL_POINTS
      //RobotMovingMode::SIMPLE_JUMPING // only after verifying the stationary pose
      RobotMovingMode::HOLD
      );

#ifdef ONE_MOTOR_TEST
  one_motor_test    = new OneMotorTest   ( can_motors_forward, 2, robot_dog_config );
#endif

#ifdef THREE_MOTORS_TEST
  three_motors_test = new ThreeMotorsTest( can_motors_forward, 1, 2, 3, robot_dog_config );
#endif

#ifdef TWO_LEGS_TEST
#ifdef TEST_FORWARD_MOTORS
  two_legs_test = new TwoLegsTest( can_motors_forward,  0, 2, 3,  1, 4, 5,  robot_dog_config );
#else
  two_legs_test = new TwoLegsTest( can_motors_backward,  0, 2, 3,  1, 4, 5,  robot_dog_config );
#endif
#endif
}

#ifdef USE_SCREEN_BUFFERING
#define FLUSH_FULL_SCREEN_BUFFER \
  do \
  { \
    gr.flushBufferUsingDMA(); \
    gr.waitForPreviousDMA(); \
  } while ( !gr.isEntireScreen_transmittedToDMA() );
#endif

#define USE_MY_TIM3



extern "C" volatile uint32_t rx_frames_by_bus[2];

/*
// Reading PSR resets LEC to 7, so it is read exactly once.
static void dumpFdcan( char const* name, FDCAN_HandleTypeDef& h, GPIO_TypeDef* rx_port, u16 rx_pin )
{
  FDCAN_GlobalTypeDef* f = h.Instance;
  const u32 cccr = f->CCCR, psr = f->PSR, ecr = f->ECR, rxf0s = f->RXF0S, ir = f->IR;

  // Does the transceiver ever pull RX low (dominant)?
  u32 low = 0, total = 0;
  const u32 t0 = HAL_GetTick();
  while ( HAL_GetTick() - t0 < 100 )
  {
    if ( (rx_port->IDR & rx_pin) == 0 )
      ++low;
    ++total;
  }

  logg( "%s  INIT %lu  ACT %lu  LEC %lu  EP %lu  BO %lu  TEC %lu  REC %lu  fifo0 %lu  RF0N %lu  IE %08lX  ILE %lu  rx_low %lu/%lu",
        name, cccr & 1u,
        (psr >> 3) & 3u,   // 0 sync, 1 idle, 2 receiving, 3 transmitting
        psr & 7u,          // 0 ok, 1 stuff, 2 form, 3 ACK, 4 bit1, 5 bit0, 6 CRC, 7 no change
        (psr >> 5) & 1u, (psr >> 7) & 1u,
        ecr & 0xFFu, (ecr >> 8) & 0x7Fu,
        rxf0s & 0x7Fu, ir & 1u, f->IE, f->ILE, low, total );
}
*/

// Reading ECR resets CEL, so 'errors' = protocol errors since the previous call.
void logBusErrors( MyCan& can )
{
  FDCAN_GlobalTypeDef* f = can.getHandle()->Instance;
  const int bus = (f == FDCAN1) ? 0 : 1;
  const u32 ecr = f->ECR;
  const u32 psr = f->PSR;
  logg( "FDCAN%d  frames %lu  errors %lu  TEC %lu  REC %lu  LEC %lu  EP %lu",
        bus + 1, rx_frames_by_bus[bus],
        (ecr >> 16) & 0xFFu, ecr & 0xFFu, (ecr >> 8) & 0x7Fu, psr & 7u, (psr >> 5) & 1u );
}

void App::run()
{
  logg( "App::run()" );

#ifdef USE_GRAPHICS_TESTS
  gr.runAllSpeedTests();
#endif

/*
#ifdef USE_SCREEN_BUFFERING
  gr.fillScreen( COLOR_BLUE, true );
  FLUSH_FULL_SCREEN_BUFFER
  HAL_Delay( 1000 );
  gr.fillScreen( COLOR_RED, true );
  FLUSH_FULL_SCREEN_BUFFER
  HAL_Delay( 1000 );
  gr.fillScreen( COLOR_GREEN, true );
  FLUSH_FULL_SCREEN_BUFFER
  HAL_Delay( 1000 );
  gr.fillScreen( COLOR_BLACK, true );
  FLUSH_FULL_SCREEN_BUFFER
  HAL_Delay( 1000 );
  gr.fillScreen( COLOR_BLUE, true );

  TextAttr attr;
  attr.bk_color = COLOR_BLUE;
  attr.color = COLOR_WHITE;
  attr.origin_x = 10;
  attr.origin_y = 10;
  attr.font = &font_16x26;

  gr.drawString( attr, "ZygoBot 0.0.1", true, 1 );

  attr.origin_y = 50;
  gr.drawString( attr, modeName( robot->movingMode() ), true, 1 );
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
  HAL_Delay( 1000 );
  gr.fillScreen( COLOR_GREEN, false );
  HAL_Delay( 1000 );
  gr.fillScreen( COLOR_BLACK, false );
  HAL_Delay( 1000 );
  gr.fillScreen( COLOR_BLUE, false );
#endif
*/
  //while ( true ) {}

  //ui.redrawAllDirect( true );
  ui.redraw( true );
  ui.redrawCurrentMode( robot->movingMode() );
  ui.redrawDesiredMode( desired_mode );

#ifdef USE_SCREEN_BUFFERING
  FLUSH_FULL_SCREEN_BUFFER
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

  //while ( true ) {}

#if 0 // CAN diagnostics, motors untouched
  for ( int i = 0; i < 10; ++i )
  {
    // TX probe: RTR "get bus voltage/current" to node 2 on each bus (read-only request)
    can_motors_backward.sendStd( 2, 0x17, nullptr, 0, true );
    can_motors_forward .sendStd( 2, 0x17, nullptr, 0, true );
    HAL_Delay( 500 );

    logg( "rx frames: FDCAN1 %lu   FDCAN2 %lu", rx_frames_by_bus[0], rx_frames_by_bus[1] );
    dumpFdcan( "FDCAN1 rear ", *can_motors_backward.getHandle(), GPIOA, GPIO_PIN_11 );
    dumpFdcan( "FDCAN2 front", *can_motors_forward .getHandle(), GPIOB, GPIO_PIN_5  );
  }
  while ( true ) {}
#endif

#ifdef ONE_MOTOR_TEST
  one_motor_test->runTests0_zeroPosition();
#endif

#ifdef THREE_MOTORS_TEST
  three_motors_test->runTests0_zeroPosition();
  //three_motors_test->runTests();
  //three_motors_test->runTests2();
#endif

#ifdef TWO_LEGS_TEST
  two_legs_test->runTests0_zeroPosition( true );
  //two_legs_test->runTests( true );
#endif

  //robot->disarmAllLegs();
  //while ( true ) {}

  if ( !robot->init() )
  {
    DOG_LOG_ERR( "App: robot NOT initialized - entering FAULT loop" );
    g_dbg_screen_logger->log( "robot->init() FAILED" );
    robot->disarmAllLegs();

    u32 last_log_t = 0;
    while ( true )
    {
      logg( "-------------" );
      can_motors_forward .checkCanHealth( 200 );
      can_motors_backward.checkCanHealth( 200 );

      const u32 now = HAL_GetTick();
      if ( now - last_log_t >= 2000 )
      {
        last_log_t = now;
        DOG_LOG_ERR( "FAULT: robot disarmed. Fix the cause and power-cycle." );
      }

      HAL_Delay( 4000 );
      //HAL_IWDG_Refresh( &hiwdg );  // if the watchdog is on
    }
  }

  //robot->disarmAllLegs();
  //while ( true ) {}

  // Main cycle

#ifdef USE_MY_TIM3
  constexpr u32 MIN_DT_US =  2'000;  //  2 ms
  constexpr u32 MAX_DT_US = 20'000;  // 20 ms
  constexpr Real US_TO_SEC = Real(1.0e-6);

  u32 prev_time_us = curMicrosecond();
#else
  constexpr Real MIN_DT = Real(0.002);
  constexpr Real MAX_DT = Real(0.020);

  DeltaTimer loop_timer;
#endif

  u32 last_bus_log_ms = 0;

  u32 last_iq_request_ms = 0;
  u32 last_iq_log_ms = 0;

  u32 k = 0;
  while ( true )
  {
    ++k;
    if ( (k % 10) == 0 )
      phys_ui.update(); // TODO: to interrupts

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

    const u32 now_ms = HAL_GetTick();
    if ( now_ms - last_bus_log_ms >= 3000 )
    {
      last_bus_log_ms = now_ms;
      logBusErrors( can_motors_forward );
      logBusErrors( can_motors_backward );
    }

    robot->updateController( dt );

    // Request FL currents every 100...200 ms.
    if ( now_ms - last_iq_request_ms >= 100 )
    {
      last_iq_request_ms = now_ms;

      RobotDog_Leg& leg1 = robot->legFL();
      RobotDog_Leg& leg2 = robot->legFR();
      RobotDog_Leg& leg3 = robot->legRL();
      RobotDog_Leg& leg4 = robot->legRR();

      leg1.hip ().requestIq();
      leg1.knee().requestIq();

      leg2.hip ().requestIq();
      leg2.knee().requestIq();

      leg3.hip ().requestIq();
      leg3.knee().requestIq();

      leg4.hip ().requestIq();
      leg4.knee().requestIq();
    }

    // Output the results once per second
    if ( now_ms - last_iq_log_ms >= 1000 )
    {
      last_iq_log_ms = now_ms;

      takeAllMotorsSnapshot();

      RobotDog_Leg const& leg1 = robot->legFL();
      RobotDog_Leg const& leg2 = robot->legFR();
      RobotDog_Leg const& leg3 = robot->legRL();
      RobotDog_Leg const& leg4 = robot->legRR();

      const auto& hip1  = motors_snapshot[leg1.hip ().motorId()];
      const auto& knee1 = motors_snapshot[leg1.knee().motorId()];

      const auto& hip2  = motors_snapshot[leg2.hip ().motorId()];
      const auto& knee2 = motors_snapshot[leg2.knee().motorId()];

      const auto& hip3  = motors_snapshot[leg3.hip ().motorId()];
      const auto& knee3 = motors_snapshot[leg3.knee().motorId()];

      const auto& hip4  = motors_snapshot[leg4.hip ().motorId()];
      const auto& knee4 = motors_snapshot[leg4.knee().motorId()];

      logg( "-------------" );
      const float target_knee3 = leg3.knee().targetAngleDeg();
      const float actual_knee3 = leg3.knee().curPosDeg(false);
      const float error_knee3  = target_knee3 - actual_knee3;

      const float target_knee4 = leg4.knee().targetAngleDeg();
      const float actual_knee4 = leg4.knee().curPosDeg(false);
      const float error_knee4  = target_knee4 - actual_knee4;

      logg( "FL HIP: Iq_set %.2f  Iq_meas %.2f  age %lu ms   KNEE: Iq_set %.2f  Iq_meas %.2f  age %lu ms",
        hip1 .iq.setpoint, hip1 .iq.measured, now_ms - hip1 .iq.last_t,
        knee1.iq.setpoint, knee1.iq.measured, now_ms - knee1.iq.last_t
      );

      logg( "FR HIP: Iq_set %.2f  Iq_meas %.2f  age %lu ms   KNEE: Iq_set %.2f  Iq_meas %.2f  age %lu ms",
        hip2 .iq.setpoint, hip2 .iq.measured, now_ms - hip2 .iq.last_t,
        knee2.iq.setpoint, knee2.iq.measured, now_ms - knee2.iq.last_t
      );

      logg( "RL HIP: Iq_set %.2f  Iq_meas %.2f  age %lu ms   KNEE: Iq_set %.2f  Iq_meas %.2f  age %lu ms   target %.2f  actual %.2f  error %.2f",
        hip3 .iq.setpoint, hip3 .iq.measured, now_ms - hip3 .iq.last_t,
        knee3.iq.setpoint, knee3.iq.measured, now_ms - knee3.iq.last_t,
        target_knee3, actual_knee3, error_knee3
      );

      logg( "RR HIP: Iq_set %.2f  Iq_meas %.2f  age %lu ms   KNEE: Iq_set %.2f  Iq_meas %.2f  age %lu ms   target %.2f  actual %.2f  error %.2f",
        hip4 .iq.setpoint, hip4 .iq.measured, now_ms - hip4 .iq.last_t,
        knee4.iq.setpoint, knee4.iq.measured, now_ms - knee4.iq.last_t,
        target_knee4, actual_knee4, error_knee4
      );
      logg( "" );
    }

    //
    //updateUi();
  }
}

/*
void App::updateUi()
{
  if ( should_be_redrawn )
  {
    should_be_redrawn = false;
    redraw();
  }
}
*/

void App::onLeft_ButtonPressed()
{
  logg( "onLeft_ButtonPressed()" );
  int k = (int)desired_mode - 1;

  if ( k < 0 )
    desired_mode = RobotMovingMode::SIMPLE_JUMPING;
  else
    desired_mode = (RobotMovingMode)k;

  ui.redrawDesiredMode( desired_mode );

#ifdef USE_SCREEN_BUFFERING
  FLUSH_FULL_SCREEN_BUFFER
  //gr.waitForPreviousDMA();
  //gr.flushBufferUsingDMA();
#endif
}

void App::onRight_ButtonPressed()
{
  logg( "onRight_ButtonPressed()" );
  int k = (int)desired_mode + 1;

  if ( k > (int)RobotMovingMode::SIMPLE_JUMPING )
    desired_mode = RobotMovingMode::HOLD;
  else
    desired_mode = (RobotMovingMode)k;

  ui.redrawDesiredMode( desired_mode );

#ifdef USE_SCREEN_BUFFERING
  FLUSH_FULL_SCREEN_BUFFER
  //gr.waitForPreviousDMA();
  //gr.flushBufferUsingDMA();
#endif
}

void App::onOk_ButtonPressed()
{
  logg( "onOk_ButtonPressed()" );
  robot->setMovingMode( desired_mode );
  ui.redrawCurrentMode( robot->movingMode() );

#ifdef USE_SCREEN_BUFFERING
  FLUSH_FULL_SCREEN_BUFFER
  //gr.waitForPreviousDMA();
  //gr.flushBufferUsingDMA();
#endif
}
