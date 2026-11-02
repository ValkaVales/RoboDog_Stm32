#include "main.h"
#include "app.h"
#include "../Config/pin_config.h"
#include "Dbg/dbg.h"
#include "Timer/cur_time.h"
#include "Timer/delta_timer.h"
#include <stdio.h>
#include <cmath>


extern "C" volatile uint32_t rx_frames_by_bus[2];

#define LOG_IQ_PEAKS_IN_MAIN_CYCLE 1
#define LOG_LOTS_IQS_IN_MAIN_CYCLE 1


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

  , desired_mode ( RobotMovingMode::SLOW_SQUAT )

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
  setup.leg_fl.motor0_kt_nm_per_a = 0.83f; // abduction: LA8308 + printed 9:1
  setup.leg_fl.motor1_kt_nm_per_a = 0.61f; // hip:  standard GIM6010-8
  setup.leg_fl.motor2_kt_nm_per_a = 0.61f; // knee: standard GIM6010-8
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
  setup.leg_fr.motor0_kt_nm_per_a = 0.83f;
  setup.leg_fr.motor1_kt_nm_per_a = 0.61f;
  setup.leg_fr.motor2_kt_nm_per_a = 0.61f;
  // rear-left
  setup.leg_rl.can            = &can_motors_backward;
  setup.leg_rl.motor0_node_id = 1;
  setup.leg_rl.motor1_node_id = 2;
  setup.leg_rl.motor2_node_id = 3;
  setup.leg_rl.motor0_angle_addon_deg =  21.0f;
  setup.leg_rl.motor1_angle_addon_deg = -22.0f;
  setup.leg_rl.motor2_angle_addon_deg = -54.0f;
  setup.leg_rl.motor0_inverted = true;
  setup.leg_rl.motor1_inverted = false;
  setup.leg_rl.motor2_inverted = true;
  setup.leg_rl.motor0_kt_nm_per_a = 0.83f;
  setup.leg_rl.motor1_kt_nm_per_a = 1.25f; // hip: HIGH-TORQUE GIM6010-8
  setup.leg_rl.motor2_kt_nm_per_a = 0.61f;
  // rear-right
  setup.leg_rr.can            = &can_motors_backward;
  setup.leg_rr.motor0_node_id = 0;
  setup.leg_rr.motor1_node_id = 4;
  setup.leg_rr.motor2_node_id = 5;
  setup.leg_rr.motor0_angle_addon_deg =  14.0f;
  setup.leg_rr.motor1_angle_addon_deg =  13.0f;
  setup.leg_rr.motor2_angle_addon_deg = -46.0f;
  setup.leg_rr.motor0_inverted = true;
  setup.leg_rr.motor1_inverted = false;
  setup.leg_rr.motor2_inverted = true;
  setup.leg_rr.motor0_kt_nm_per_a = 0.83f;
  setup.leg_rr.motor1_kt_nm_per_a = 1.25f; // hip: HIGH-TORQUE GIM6010-8
  setup.leg_rr.motor2_kt_nm_per_a = 0.61f;
  //
  robot = new RobotDog(
      setup,
      robot_dog_config,
      //RobotMovingMode::PHASE_BASED_PARAMETRIC
      //RobotMovingMode::GOAL_POINTS
      //RobotMovingMode::SIMPLE_JUMPING // only after verifying the stationary pose
      RobotMovingMode::HOLD
      //RobotMovingMode::SLOW_SQUAT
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

  // Diagnostic logging only; actuator targets, gains and limits are unchanged.
  Gim6010* const trace_motors[MOTORS_COUNT] = {
    &robot->legFL().abduction(),  &robot->legFL().hip(),  &robot->legFL().knee(),
    &robot->legFR().abduction(),  &robot->legFR().hip(),  &robot->legFR().knee(),
    &robot->legRL().abduction(),  &robot->legRL().hip(),  &robot->legRL().knee(),
    &robot->legRR().abduction(),  &robot->legRR().hip(),  &robot->legRR().knee()
  };

  const char* const trace_names[MOTORS_COUNT] = {
    "FL_A", "FL_H", "FL_K", "FR_A", "FR_H", "FR_K",
    "RL_A", "RL_H", "RL_K", "RR_A", "RR_H", "RR_K"
  };

#if LOG_IQ_PEAKS_IN_MAIN_CYCLE
  struct IqPeak
  {
    float measured = 0;
    float setpoint = 0;

    u32 samples = 0;
  };

  IqPeak iq_peaks[MOTORS_COUNT] = {};
#endif

  // Zero means disabled or BLOCKING logs: never run high-rate diagnostics then.
  const u32 trace_baud = dbgDmaBaudRate();

  // Budget ~1536 bytes per sample plus ordinary logs; leave UART headroom.
  const u32 trace_period_ms = trace_baud >= 921600 ? 20
                            : trace_baud >= 460800 ? 40
                            : trace_baud >= 230400 ? 80
                            : trace_baud >= 115200 ? 160 : 0;

  u32 last_trace_ms = HAL_GetTick();
  u32 last_iq_request_ms    = last_trace_ms;
  u32 last_iq_peaks_log_ms  = last_trace_ms;
  u32 last_bus_log_ms       = last_trace_ms;
  u32 last_health_ms        = last_trace_ms;

  u32 trace_seq   = 0;
  u32 iq_cursor   = 0;

  u32 loop_max_us   = 0;
  u32 loop_overruns = 0;

  u32 previous_enc_t[MOTORS_COUNT] = {};
  u32 previous_iq_t [MOTORS_COUNT] = {};

  logg( "TRACE,v1,baud=%lu,period_ms=%lu,mode=%d", (unsigned long)trace_baud, (unsigned long)trace_period_ms, (int)robot->movingMode() );
  logg( "# T,seq,t_ms,motor,target_deg,actual_deg,vel_deg_s,iq_set_A,iq_A,enc_age_ms,iq_age_ms,new_mask,state,axis_error_hex,hb_age_ms" );
  logg( "# Angles: actuator OUTPUT coordinates; knee=a2=q1+q2, NOT relative knee q2. Iq: native motor sign." );
  logg( "# new_mask: bit0=encoder changed, bit1=Iq changed; age=-1 means never received; target=nan means no target." );
  logg( "# H,t_ms,mode,loop_max_us,overruns (last interval). seq increments per snapshot; gaps indicate lost log rows." );

  if ( trace_period_ms == 0 )
    logg( "TRACE disabled: need DMA UART logging at >=115200 baud. Recommended 921600 baud for 50 Hz snapshots." );
  else
  if ( trace_period_ms > 20 )
    logg( "TRACE reduced rate: set logging UART AND terminal to 921600 baud for 50 Hz snapshots." );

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
    const u32 raw_loop_us = elapsed_us;
    if ( elapsed_us > MAX_DT_US )
    {
      logErr( "Main Cycle, too big DT: %lu", (unsigned long)elapsed_us );
      elapsed_us = MAX_DT_US;
    }

    const Real dt = Real(elapsed_us) * US_TO_SEC;
#else
    while ( loop_timer.elapsedSec() < MIN_DT )
    {
      __NOP();
    }

    Real dt = loop_timer.restartSec();
    const u32 raw_loop_us = (u32)(dt * 1000000.0f);

    if ( dt > MAX_DT )
    {
      //reportControlLoopOverrun( dt );
      logErr( "Main Cycle, too big DT: %0.7f", dt );
      dt = MAX_DT;
    }
#endif

    updMax( loop_max_us, raw_loop_us );
    if ( raw_loop_us > 20000 )
      ++loop_overruns;

    // Control first. All logged targets below are the latest accepted TX targets.
    robot->updateController( dt );
    const u32 now_ms = HAL_GetTick();

    // One read-only request per tick, alternating CAN buses, no waiting/catch-up. Nominal 2 ms loop: each motor is polled every 24 ms (~42 Hz).
    if ( trace_period_ms != 0 && now_ms - last_iq_request_ms >= 2 )
    {
      last_iq_request_ms = now_ms;

      const u32 motor_index = (iq_cursor % 2) * 6 + iq_cursor / 2;

      trace_motors[motor_index]->requestIq();
      iq_cursor = (iq_cursor + 1) % MOTORS_COUNT;
    }

    if ( trace_period_ms != 0 && now_ms - last_trace_ms >= trace_period_ms )
    {
      last_trace_ms = now_ms;

      takeAllMotorsSnapshot();

      const u32 sample_ms = HAL_GetTick();
      ++trace_seq;

      for ( int i = 0; i < MOTORS_COUNT; ++i )
      {
        Gim6010& motor = *trace_motors[i];

        const MotorState& state = motors_snapshot[motor.motorId()];

        const u32 enc_t = state.encoder.last_t;
        const u32 iq_t  = state.iq.last_t;

        const unsigned fresh = (enc_t != 0 && enc_t != previous_enc_t[i] ? 1u : 0u)
                             | (iq_t  != 0 && iq_t  != previous_iq_t [i] ? 2u : 0u);

        previous_enc_t[i] = enc_t;
        previous_iq_t [i] = iq_t;

#if LOG_IQ_PEAKS_IN_MAIN_CYCLE
        // Update peaks
        const auto& iq = state.iq;
        auto& peak = iq_peaks[i];

        if ( fresh == 0b11  &&  std::isfinite(iq.measured) &&  std::isfinite(iq.setpoint) )
        {
          if ( peak.samples == 0  ||  std::fabs(iq.measured) > std::fabs(peak.measured) )
          {
            peak.measured = iq.measured;
            peak.setpoint = iq.setpoint;
          }

          ++peak.samples;
        }
#endif

#if LOG_LOTS_IQS_IN_MAIN_CYCLE
        // These getters read the SAME snapshot; never request a new one here.
        logg( "T,%lu,%lu,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%ld,%ld,%u,%u,%lX,%ld",
            (unsigned long)trace_seq,
            (unsigned long)sample_ms,
            trace_names[i],
            motor.hasTargetAngle() ? motor.targetAngleDeg() : NAN,
            enc_t ? motor.curPosDeg(false) : NAN,
            enc_t ? motor.curVelocityDegPerSec(false) : NAN,
            iq_t ? state.iq.setpoint : NAN,
            iq_t ? state.iq.measured : NAN,
            enc_t ? (long)(u32)(sample_ms - enc_t) : -1L,
            iq_t  ? (long)(u32)(sample_ms - iq_t ) : -1L,
            fresh,
            (unsigned)state.heartbeat.axis_state,
            (unsigned long)state.heartbeat.axis_error,
            state.heartbeat.last_t ? (long)(u32)(sample_ms - state.heartbeat.last_t) : -1L
          );
#endif // LOG_LOTS_IQS_IN_MAIN_CYCLE
      }
    }

    if ( now_ms - last_health_ms >= 1000 )
    {
      last_health_ms = now_ms;
      logg( "H,%lu,%d,%lu,%lu", (unsigned long)now_ms, (int)robot->movingMode(), (unsigned long)loop_max_us, (unsigned long)loop_overruns );
      loop_max_us = 0;
      loop_overruns = 0;
    }

#if LOG_IQ_PEAKS_IN_MAIN_CYCLE
    // Log maximum absolute current once per second
    if ( now_ms - last_iq_peaks_log_ms >= 1000 )
    {
      last_iq_peaks_log_ms = now_ms;

      const char* names[LEGS_COUNT] = { "FL", "FR", "RL", "RR" };

      logg( "---------- Iq PEAKS ----------" );

      for ( int leg = 0; leg < LEGS_COUNT; ++leg )
      {
        const auto& abduction = iq_peaks[leg * 3];
        const auto& hip       = iq_peaks[leg * 3 + 1];
        const auto& knee      = iq_peaks[leg * 3 + 2];

        logg( "%s: ABD %+.2f (set %+.2f)  HIP %+.2f (set %+.2f)  KNEE %+.2f (set %+.2f)  n=%lu/%lu/%lu",
            names[leg],
            abduction.measured, abduction.setpoint,
            hip.measured, hip.setpoint,
            knee.measured, knee.setpoint,
            (unsigned long)abduction.samples,
            (unsigned long)hip.samples,
            (unsigned long)knee.samples
        );
      }

      // Reset peak values, but preserve last_t!
      for ( auto& peak : iq_peaks )
      {
        peak.measured = 0;
        peak.setpoint = 0;
        peak.samples  = 0;
      }
    }
#endif

    if ( now_ms - last_bus_log_ms >= 3000 )
    {
      last_bus_log_ms = now_ms;
      logBusErrors( can_motors_forward );
      logBusErrors( can_motors_backward );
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
