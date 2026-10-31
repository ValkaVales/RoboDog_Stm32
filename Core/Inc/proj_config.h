//#pragma once // Should be added for both C and C++

#define USE_UART_LOGS
#define USE_UART_DMA

// -------------------------------------------------------------------- Display
//#define USE_GRAPHICS_TESTS

//#define USE_SCREEN_BUFFERING // Screen buffering is always used for I2C display
#define MAX_BUFFERED_HEIGHT 240  // Limited only by memory (120 kb from 128 kb for G474). Should be 35 for stm32f103c8b6
//#define USE_STATIC_SCREEN_BUF_NOT_DYNAMICALLY_ALLOCATED

// ---------------------------------------------- SPI displays
#define USE_ST7789
//#define USE_ST7789_V2 // Better version of st7789

// ---------------------------------------------- Sensors

// ---------------------------------------------- Motors
#define USE_GIM6010


// ---------------------------------------------- Fonts
//#define USE_FONT_5X7_ONE_BYTE_PER_PIXEL
//#define USE_FONT_5X7_ONE_BYTE_PER_PIXEL_VERSION2
#define USE_FONT_6X8
#define USE_FONT_7x10
#define USE_FONT_11x18
//#define USE_FONT_16x24
#define USE_FONT_16x26

// ---------------------------------------------- Connection forcing
//#define FORSE_I2C
//#define FORSE_SPI

