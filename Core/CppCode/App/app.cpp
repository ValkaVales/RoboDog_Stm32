#include "main.h"
#include "app.h"
#include "Common/common.h"
#include "../Config/pin_config.h"
#include "Dbg/dbg.h"
#include "Timer/cur_time.h"


App::App(
    SPI_HandleTypeDef * hspi
    )
  : prev_t  ( 0UL )

  , spi_ports (
      SPI1_DC_PORT,    SPI1_DC_PIN,
      LCD_RESET_PORT,  LCD_RESET_PIN,
      LCD_CS_PORT,     LCD_CS_PIN
      )

  , lcd (
      hspi,
      spi_ports,
      LcdAndTouch::LCD_ST7789_240x320,
      ScreenOrientation::LANDSCAPE
      )
  , gr( lcd )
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

  while ( true )
  {
    //u32 cur_t = curMicrosecond();
    //u32 dti = cur_t - was_t;

    //was_t = cur_t;
    //float dt = dti / 1000000.0f;
  }
}

