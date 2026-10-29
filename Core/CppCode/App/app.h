#pragma once

#include "Display/MyGraphics/my_graphics.h"
#include "Sensor/MagneticEncoder/Mt6701/mt6701.h"
#include "RobotDog/robot_dog.h"
#include "UI/ui_controller.h"
#include "PhysicalUI/physical_ui.h"
#include "DbgScreenLogger/dbg_screen_logger.h"
#include "TestMotors/three_motors_test.h"
#include "TestMotors/one_motor_test.h"
#include "TestMotors/two_legs_test.h"


class App : public PhysUiCallback
{
private:
  u32 prev_t;

  SpiPorts spi_ports_lcd;
  LcdAndTouch lcd;
  MyGraphics gr;

  UiController ui;
  PhysicalUi phys_ui;
  DbgScreenLogger dbg_screen_logger;

  bool should_be_redrawn;

  SpiPorts spi_ports_mt6701;
  Mt6701 mt6701;

  MyCan can_motors_forward;
  MyCan can_motors_backward;

  RobotDogConfig robot_dog_config;

  RobotMovingMode desired_mode;

#ifdef ONE_MOTOR_TEST
  OneMotorTest* one_motor_test;
#endif
#ifdef THREE_MOTORS_TEST
  ThreeMotorsTest* three_motors_test;
#endif
#ifdef TWO_LEGS_TEST
  TwoLegsTest* two_legs_test;
#endif

  RobotDog* robot;

public:
  App(
    SPI_HandleTypeDef * hspi_lcd,
    SPI_HandleTypeDef * hspi_mt6701,
    FDCAN_HandleTypeDef * hfdcan_motors_forward,
    FDCAN_HandleTypeDef * hfdcan_motors_backward
    );
  ~App();

  void run();

  // PhysUiCallback
  virtual void onLeft_ButtonPressed ();
  virtual void onRight_ButtonPressed();
  virtual void onOk_ButtonPressed   ();

private:
  void makeRobotDog();

  //void redraw();
  //void updateUi();
};
