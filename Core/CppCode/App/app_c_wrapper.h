#pragma once

#include "Config/the_lib_config.hpp"

#ifdef __cplusplus
extern "C" {
#endif


void initApp(
    SPI_HandleTypeDef   * hspi,
    UART_HandleTypeDef  * dbg_huart
  );

void runApp();

void logString( char const * s );


#ifdef __cplusplus
} // extern "C"
#endif
