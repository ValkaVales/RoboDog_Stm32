#pragma once

#include "Display/MyGraphics/my_graphics.h"
#include "Sensor/MagneticEncoder/Mt6701/mt6701.h"
#include "RobotDog/robot_dog.h"
//#include "Motor/Gim6010/gim6010.h"


class App
{
private:
  u32 prev_t;

  SpiPorts spi_ports_lcd;
  LcdAndTouch lcd;
  MyGraphics gr;

  SpiPorts spi_ports_mt6701;
  Mt6701 mt6701;

  MyCan can_motors;
  RobotDog robot;
  //Gim6010 motor1;
  //Gim6010 motor2;
  //Gim6010 motor3;

public:
  App(
    SPI_HandleTypeDef * hspi_lcd,
    SPI_HandleTypeDef * hspi_mt6701,
    FDCAN_HandleTypeDef * hfdcan_motors
    );
  ~App();

  void run();

private:
};
