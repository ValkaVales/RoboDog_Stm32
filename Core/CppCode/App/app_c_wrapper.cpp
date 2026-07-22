#include "main.h"
#include "app_c_wrapper.h"
#include "app.h"
#include "Dbg/dbg.h"
#include "Timer/cur_time.h"


App * g_app = NULL;

extern "C" void initApp(
    SPI_HandleTypeDef  * hspi_lcd,
    SPI_HandleTypeDef  * hspi_mt6701,
    FDCAN_HandleTypeDef * hfdcan_motors_forward,
    FDCAN_HandleTypeDef * hfdcan_motors_backward,
    UART_HandleTypeDef * dbg_huart
    )
{
  //initDelay();
  initDbg( dbg_huart );

  g_app = new App(
    hspi_lcd,
    hspi_mt6701,
    hfdcan_motors_forward,
    hfdcan_motors_backward
    );
}

extern "C" void runApp()
{
  g_app->run();
}

extern "C" void logString( char const * s )
{
  logg( s );
}

