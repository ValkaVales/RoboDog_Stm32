#pragma once

#include "Display/MyGraphics/my_graphics.h"


class App
{
private:
  u32 prev_t;

  SpiPorts spi_ports;
  LcdAndTouch lcd;
  MyGraphics gr;

public:
  App(
    SPI_HandleTypeDef * hspi
    );
  ~App();

  void run();

private:
};
