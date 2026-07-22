#pragma once

#include "Config/the_lib_config.hpp"

#ifdef __cplusplus
extern "C" {
#endif


void initApp(
    SPI_HandleTypeDef  * hspi_lcd,
    SPI_HandleTypeDef  * hspi_mt6701,
    FDCAN_HandleTypeDef * hfdcan_motors_forward,
    FDCAN_HandleTypeDef * hfdcan_motors_backward,
    UART_HandleTypeDef * dbg_huart
  );

void runApp();

void logString( char const * s );


#ifdef __cplusplus
} // extern "C"
#endif
