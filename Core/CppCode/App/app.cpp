#include "main.h"
#include "app.h"
#include "Common/common.h"
#include "../Config/pin_config.h"
#include "Dbg/dbg.h"
#include "Timer/cur_time.h"
#include <stdio.h>


const u8 MOTOR1_NODE_ID = 1;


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
  , motor1( can_motors, MOTOR1_NODE_ID )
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

  motor1.init();
  motor1.setModeVelocity();
  motor1.setStateClosedLoop();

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

  motor1.stop();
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

