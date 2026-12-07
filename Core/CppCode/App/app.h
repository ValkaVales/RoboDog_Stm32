#pragma once

#include "Display/MyGraphics/my_graphics.h"
#include "Sensor/MagneticEncoder/Mt6701/mt6701.h"
#include "RobotDog/robot_dog.h"
#include "OperatorUI/operator_ui.h"
#include "UI/init_screen.h"
#include "UI/zero_cal_screen.h"


// The composition root: owns the hardware objects and the robot, runs the start-up and the control loop.
// Everything else lives next to it:
//   app_config.h              - every switch (start mode, menu, bench shortcuts, telemetry)
//   robot_wiring.cpp          - CAN ids, zero addons, directions, Kt of the 12 drives
//   control_loop_timer.h      - the fixed 2 ms tick
//   Diagnostics/telemetry.*   - T / H / Iq peak / bus counter logs (UART)
//   Guards/battery_guard.*    - low battery: HOLD only, then lie down
//   Guards/motor_load_guard.* - RMS torque of every drive against its continuous rating (and the Iq polling)
//   robot_motors.*            - the 12 drives as one list, for the two above
//   Diagnostics/bench_tests.* - motor tests, CAN diagnostics, graphics tests
//   Ui/operator_ui.*          - screen + buttons, non-blocking; Ui/error_log.* - errors for the screen
class App
{
private:
  SpiPorts spi_ports_lcd;
  LcdAndTouch lcd;
  MyGraphics gr;

  UiController screen;
  OperatorUI   operator_ui;
  InitScreen   init_screen; // the start-up's own screen (RobotDog::init() reports to it drive by drive)
  ZeroCalScreen zero_screen; // the zero calibration's results, when there are new ones
  int          shown_zero_results = 0; // ZeroCalibrationController::resultsVersion() last shown

  SpiPorts spi_ports_mt6701;
  Mt6701   mt6701; // not used by the robot yet; constructed so its CS pin is configured

  MyCan can_motors_front; // FDCAN1, bus index 0 (main.c: initApp( ..., &hfdcan1, &hfdcan2, ... ))
  MyCan can_motors_rear;  // FDCAN2, bus index 1

  RobotDogConfig robot_dog_config;
  RobotDog* robot = nullptr;

public:
  App(
    SPI_HandleTypeDef * hspi_lcd,
    SPI_HandleTypeDef * hspi_mt6701,
    FDCAN_HandleTypeDef * hfdcan_motors_forward,
    FDCAN_HandleTypeDef * hfdcan_motors_backward
    );
  ~App();

  void run();

private:
  bool startCan();
  void runControlLoop();
  void updateZeroCalScreen( u32 now_ms ); // the results table, once, over the operator screen until a button

  // Dead ends: the robot is disarmed (or was never armed), the screen keeps showing why, the buttons do nothing harmful.
  [[noreturn]] void haltWithMessage( char const* status );
  [[noreturn]] void faultLoop();
};
