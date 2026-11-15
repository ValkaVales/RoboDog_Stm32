#pragma once

// Every switch of the application in one place. Nothing else in App/ needs editing to change what the robot does at power-up.

#include "RobotDog/dog_consts.h"
#include "RobotDog/gait_generator.h"


// ============================================================================================ robot
// The mode init() starts the robot in. Later it is changed with the buttons (APP_MENU_ITEMS).
#define APP_INITIAL_MODE  RobotMovingMode::HOLD

// What Left / Right step through, in this order: { mode, gait }. The gait is used only with PHASE_BASED_PARAMETRIC
// (RobotDog::requestGait()); for the other modes write DogGaitType::CUSTOM. OK switches to the item shown - always through the stand pose,
// and out of a walk the robot first finishes its steps (a few seconds: the screen says "finishing steps").
//
// The gaits are the three safe presets (gait_generator.cpp, makeGaitParams()): duty 0.9, the body moves only while all four feet are down,
// the stand height, short steps. In the simulator: the centre of mass at least 35 mm inside the support polygon at every moment
// (start and stop included), gravity feed-forward up to 6.2 N*m on the most loaded knee/hip for a moment, 3.5 N*m RMS.
//   MARCH_SAFE - stepping in place, 6 s cycle. Start with this one.
//   CRAWL_SAFE - forward, 1.1 cm/s, 8 s cycle.
//   WALK_SAFE  - forward, 1.9 cm/s, 6 s cycle.
//
// Left out on purpose:
//   SIMPLE_JUMPING          - its profiles are tuned for the old -300 mm stand; from -330 the push target (-380 mm) is out of reach
//                             and the jump refuses to start. Put it back once the profiles are retuned.
//   the other gaits     - CRAWL1..4, WALK1..4, TROT, GALLOP need 10-14 N*m at the hips and knees of the 22 kg robot (the drives give 9).
//   GOAL_POINTS             - moves one leg only: a bench test, not a robot mode.
#define APP_MENU_ITEMS                                                    \
  {                                                                       \
    { RobotMovingMode::HOLD,                   DogGaitType::CUSTOM     }, \
    { RobotMovingMode::SLOW_SQUAT,             DogGaitType::CUSTOM     }, \
    { RobotMovingMode::PHASE_BASED_PARAMETRIC, DogGaitType::MARCH_SAFE }, \
    { RobotMovingMode::PHASE_BASED_PARAMETRIC, DogGaitType::CRAWL_SAFE }, \
    { RobotMovingMode::PHASE_BASED_PARAMETRIC, DogGaitType::WALK_SAFE  }, \
  }


// ============================================================================================ bench shortcuts
// Stop right after init(): every drive disarmed, the main loop never starts. For odrivetool dumps of a freshly initialized robot.
#define APP_HALT_AFTER_INIT        0

// CAN line diagnostics INSTEAD of the robot: controller state, transceiver RX activity, a read-only probe to node 2 on each bus.
// Motors are never commanded. Loops forever.
#define APP_CAN_DIAGNOSTICS_ONLY   0

// The motor bench tests (OneMotorTest / ThreeMotorsTest / TwoLegsTest) are still chosen in TestMotors/test_motors_config.h.
// If one is enabled it runs before the robot starts (see Diagnostics/bench_tests.cpp).


// ============================================================================================ telemetry (UART)
#define APP_LOG_TRACE       1  // "T,..." rows: all 12 motors every 20 / 40 / 80 ms, depending on the log UART baud
#define APP_LOG_IQ_PEAKS    1  // per-second peak |Iq| of every joint
#define APP_LOG_BUS_ERRORS  1  // FDCAN error counters every 3 s
#define APP_LOG_BATTERY     1  // "V,..." row once a second: the bus voltage as one hip drive on each CAN bus measures it

// Below this voltage the log and the screen get a "Battery LOW" error, at most every 10 s. A warning only: nothing is switched off.
// 0 = no warning. 10 LiFePO4 cells in series: 2.9 V per cell is close to empty even under load (the working plateau is ~3.2 V).
#define APP_BATTERY_WARN_V  29.0f


// ============================================================================================ main loop
#define APP_LOOP_PERIOD_US   2000  // 500 Hz control
#define APP_LOOP_MAX_DT_US  20000  // a longer tick is logged and clamped
