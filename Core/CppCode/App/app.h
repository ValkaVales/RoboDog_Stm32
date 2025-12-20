#pragma once

#include "Display/MyGraphics/my_graphics.h"
#include "Sensor/MagneticEncoder/Mt6701/mt6701.h"


class App
{
private:
  u32 prev_t;

  SpiPorts spi_ports_lcd;
  LcdAndTouch lcd;
  MyGraphics gr;

  SpiPorts spi_ports_mt6701;
  Mt6701 mt6701;

public:
  App(
    SPI_HandleTypeDef * hspi_lcd,
    SPI_HandleTypeDef * hspi_mt6701
    );
  ~App();

  void run();

private:
};
