#include "main.h"
#include "app.h"
#include "Common/common.h"
#include "../Config/pin_config.h"
#include "Dbg/dbg.h"
#include "Timer/cur_time.h"
#include <stdio.h>


const u8 MOTOR1_NODE_ID = 1;//3;
const u8 MOTOR2_NODE_ID = 2;//1;
const u8 MOTOR3_NODE_ID = 3;//2;


App::App(
    SPI_HandleTypeDef * hspi_lcd,
    SPI_HandleTypeDef * hspi_mt6701,
    FDCAN_HandleTypeDef * hfdcan_motors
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

  , can_motors( *hfdcan_motors )
  , motor1( can_motors, MOTOR1_NODE_ID, 9.0f,  15.0f )
  , motor2( can_motors, MOTOR2_NODE_ID, 8.0f,  83.0f )
  , motor3( can_motors, MOTOR3_NODE_ID, 8.0f, 135.0f, true )
{
}

App::~App()
{
}

void App::run()
{
  logg( "App::run()" );

  //u32 was_t = curMicrosecond();
#ifdef USE_GRAPHICS_TESTS
  gr.runAllSpeedTests();
#endif

#ifdef USE_SCREEN_BUFFERING
  gr.fillScreen( COLOR_BLUE, true );
  gr.flushBufferUsingDMA();
#else
  gr.fillScreen( COLOR_BLUE, false );
#endif
  //HAL_Delay( 1000 );

  if ( !can_motors.start_acceptAll() )
  {
    logErr( "FDCAN start failed" );
    while ( true ) {}
  }

  //while ( true ) {}

  motor1.reset();
  motor1.setLimits( 10.0f, 10.0f );
  motor1.calibrateEncoderIndex();
  motor1.setModePosition();
  motor1.setStateClosedLoop();

  //HAL_Delay( 5000 );

  motor1.setModeVelocity();
  motor1.setVelocity( 0.5f );

  HAL_Delay( 2000 );
  motor1.setVelocity( 0.0f );
  motor1.setModePosition();


  HomingConfig homing_config;
  homing_config.stop_angle_deg = -100.0f;
  homing_config.homing_dir     = -1.0f;
  //motor1.homeToHardStop( homing_config );
  //HAL_Delay( 1000 );
  //motor1.setAngle( 0 );

  //motor1.init();
  motor2.reset();
  motor2.setLimits( 10.0f, 10.0f );
  motor2.setModePosition();
  //motor1.setModeVelocity();
  //motor1.setAngle( 0 );
  motor2.setStateClosedLoop();

  //motor2.init();
  motor3.reset();
  motor3.setLimits( 10.0f, 10.0f );
  motor3.setModePosition();
  //motor2.setAngle( 0 );
  motor3.setStateClosedLoop();

  motor1.setAngle( 0 );
  motor2.setAngle( 0 );
  motor3.setAngle( 0 );
  HAL_Delay( 2000 );

  motor1.setAngle( 20 );
  HAL_Delay( 1000 );

  motor1.setAngle( -20 );
  HAL_Delay( 1000 );

  motor1.setAngle( 40 );
  HAL_Delay( 1000 );

  motor1.setAngle( -40 );
  HAL_Delay( 1000 );

  motor1.setAngle( 0 );
  HAL_Delay( 1000 );

#if 1
  // ---------------------------------------------- motor2 test
  motor2.setAngle( 20 );
  HAL_Delay( 1000 );

  motor2.setAngle( -20 );
  HAL_Delay( 1000 );

  //
  motor2.setAngle( 40 );
  HAL_Delay( 1000 );

  motor2.setAngle( -40 );
  HAL_Delay( 1000 );

  //
  motor2.setAngle( 60 );
  HAL_Delay( 1000 );

  motor2.setAngle( -50 );
  HAL_Delay( 1000 );

  //
  //motor2.setAngle( 80, 0.5f, 0.0f );
  //HAL_Delay( 1000 );

  //motor1.setAngle( -80, 0.5f, 0.0f );
  //HAL_Delay( 1000 );

  //
  //motor2.setAngle( 90, 0.5f, 0.0f );
  //HAL_Delay( 1000 );

  //motor1.setAngle( -100, 0.5f, 0.0f );
  //HAL_Delay( 1000 );

  //
  motor2.setAngle( 0, 0.5f, 0.0f );
  HAL_Delay( 2000 );


  // ---------------------------------------------- motor3 test
  motor3.setAngle( 20, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  motor3.setAngle( -20, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  //
  motor3.setAngle( 40, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  motor3.setAngle( -40, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  //
  motor3.setAngle( 60, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  motor3.setAngle( -60, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  //
  motor3.setAngle( 80, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  motor3.setAngle( -80, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  //
  motor3.setAngle( 100, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  motor3.setAngle( -90, 0.5f, 0.0f );
  HAL_Delay( 1000 );
/*
  //
  motor2.setAngle( 120, 0.5f, 0.0f );
  HAL_Delay( 1000 );

  motor2.setAngle( -120, 0.5f, 0.0f );
  HAL_Delay( 1000 );
*/
  //
  motor3.setAngle( 0, 0.5f, 0.0f );
  HAL_Delay( 1000 );
#endif

/*
  while ( true )
  {
    HAL_Delay( 500 );
    motor1.requestEncoderEstimates();
    //motor3.requestBusVoltageCurrent();
    motor1.readAllData();
  }
*/
  // --------------------------------------- motor3
  //motor3.init();
  //HAL_Delay( 4000 );
  motor1.reset();

  //HAL_Delay( 4000 );

  //motor3.calibrateMotor();
  //motor3.calibrateEncoder();
  //HAL_Delay( 2000 );


  motor1.setModePosition();
  motor1.setStateClosedLoop();

  int iter = 0;
  while ( true )
  {
    can_motors.checkCanHealth();

    ++iter;
    float max_speed = 1.0f + (iter % 10) * 1.5f;
    logg( "max_speed %0.3f", max_speed );
    motor1.setLimits( max_speed, 6.0f );
    motor2.setLimits( max_speed, 6.0f );
    motor3.setLimits( max_speed, 6.0f );

    motor1.setAngle( 0.0f );
    HAL_Delay( 2500 );

    for ( int k = -3; k < 5; ++k )
    {
      float pos = k * 20.0f;

      motor1.setAngle( pos );
      motor1.waitForTargetAngle();
    }

    motor1.setAngle( 0.0f );
    HAL_Delay( 2000 );

    for ( int k = -4; k < 4; ++k )
    {
      float pos = k * 20.0f;

      motor2.setAngle( pos );
      motor2.waitForTargetAngle();
    }

    motor2.setAngle( 0.0f );
    HAL_Delay( 2000 );

    for ( int k = -4; k <= 4; ++k )
    {
      float pos = k * 20.0f;

      motor3.setAngle( pos );
      motor3.waitForTargetAngle();
    }

    motor3.setAngle( 0.0f );
    HAL_Delay( 2000 );
}

  while ( true )
  {
    HAL_Delay( 2500 );
    //motor1.requestEncoderEstimates();
    //motor3.requestBusVoltageCurrent();
    //motor1.readAllData();
    motor1.logMotorState();
  }


/*
  motor3.setModePosition();
  motor3.setStateClosedLoop();
  motor3.setAngle( 0 );
  HAL_Delay( 3000 );
  motor3.setAngle( 30 );

  while ( true )
  {
    HAL_Delay( 100 );
    motor3.readAllData();
  }

  HAL_Delay( 3000 );
*/

#if 0
  motor1.setModeVelocity();
  motor1.setStateClosedLoop();
  //motor3.setModePosition();
  //motor3.setVelocity( 0 );

  //HAL_Delay( 2000 );
  //motor3.setVelocity( 0 );

  //motor3.setStateClosedLoop();
  //HAL_Delay( 3000 );

  int k = 0;
  while ( true )
  {
    ++k;
    float vel = k * 0.1f;

    motor1.setVelocity( vel );
    motor1.waitForDuration( 1000 );
  }
#endif


  motor1.setVelocity( 0.01f );
  while ( true )
  {
    HAL_Delay( 100 );
    //motor1.readAllData();
    motor1.logMotorState();
  }
  HAL_Delay( 3000 );

  motor1.setVelocity( 0.02f );
  HAL_Delay( 3000 );

  motor1.setVelocity( 0.03f );
  HAL_Delay( 3000 );

  motor1.setVelocity( 0.0f );

  while ( true )
  {
    HAL_Delay( 100 );
    //motor1.readAllData();
    motor1.logMotorState();
  }

/*
  //motor3.setModePosition();
  motor3.setAngle( 0, 0.5f, 0.5f );

  HAL_Delay( 3500 );

  motor3.setAngle( 180, 0.5f, 0.5f );

  HAL_Delay( 3500 );

  motor3.setAngle( 360, 0.5f, 0.5f );

  HAL_Delay( 3500 );

  motor3.setAngle( 360 * 2, 0.5f, 0.5f );

*/
/*
  //motor1.setModePosition();
  //motor2.setModePosition();
  //motor3.setModePosition();

  //motor1.setAngle( 0, 0.1f, 0.0f );
  //motor2.setAngle( 0, 0.5f, 0.0f );
*/

  motor1.setModeVelocity();
  HAL_Delay( 3000 );
  motor2.setVelocity( 0 );
  HAL_Delay( 3000 );

  u32 t0 = HAL_GetTick();
  const u32 T_MAX = 10000;

  while ( true )
  {
    u32 t = HAL_GetTick();
    u32 dt = t - t0;
    if ( dt >= T_MAX )
    {
      t0 = t;
      //break;
    }

    float k = (float)dt / (float)T_MAX;
    if ( k > 0.5f )
      k = 1.0f - k;

    float vel = k * 1.0f;

    motor2.setVelocity( vel );
    HAL_Delay( 1500 );

    //motor1.readAllData();
    motor1.logMotorState();
  }

  //motor3.setAngle( 180, 0.5f, 0.0f );

  //motor1.setAngle( 2, 0.5f, 0.0f );
  //HAL_Delay( 2000 );
  //motor1.setAngle( 4.096f, 0.5f, 0.0f );
  //HAL_Delay( 2000 );
  //motor1.setAngle( 6, 0.5f, 0.0f );
  //HAL_Delay( 2000 );

/*
  // -----------------------------------------
  motor1.setAngle( 40, 0.5f, 0.0f );
  HAL_Delay( 2000 );
  motor2.setAngle( 50, 0.5f, 0.0f );
  //motor3.setAngle( 180, 0.5f, 0.0f );
  HAL_Delay( 2000 );

  motor1.setAngle( -20, 0.5f, 0.0f );
  motor2.setAngle( -20, 0.5f, 0.0f );
  //motor3.setAngle( 360, 0.5f, 0.0f );
  HAL_Delay( 2000 );

  motor1.setAngle( 0, 0.5f, 0.0f );
  motor2.setAngle( 90, 0.5f, 0.0f );
  //motor3.setAngle( 180, 0.5f, 0.0f );
  HAL_Delay( 2000 );
*/
/*
  motor1.setModeVelocity();

  uint32_t t0 = HAL_GetTick();

  while ( true )
  {
    uint32_t t = HAL_GetTick();
    uint32_t dt = t - t0;
    if ( dt >= 5000 )
      break;

    float k = dt / 1000.0f;
    if ( k > 2.5f )
      k = 5.0f - k;

    float vel = k * 3.0f;

    motor1.setVelocity( vel, 0.0f );
    HAL_Delay( 100 );

    motor1.readOneData();
  }
*/
  //motor2.stopSpeed();
  //motor3.stopSpeed();
  //motor1.stopSpeed();
  motor2.setStateIdle();
  motor3.setStateIdle();
  motor1.setStateIdle();

  //
  u16 x0 = 160;
  u16 y0 = 120;
  u16 arrow_len = 100;

  char buf[200];

  while ( true )
  {
    //HAL_Delay( 1000 );

    gr.fillScreen( COLOR_BLUE, true );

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

#ifdef USE_SCREEN_BUFFERING
    gr.waitForPreviousDMA();
    gr.flushBufferUsingDMA();
#endif

    //gr.flushEntireScreenUsingDMA();

    //u32 cur_t = curMicrosecond();
    //u32 dti = cur_t - was_t;

    //was_t = cur_t;
    //float dt = dti / 1000000.0f;
  }
}

