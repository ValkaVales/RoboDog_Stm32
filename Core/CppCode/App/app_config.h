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
// APP_MENU_LIE_DOWN is the item "Lie down": OK lowers the body and releases every drive (RobotDog::requestLieDown()) -
// the way to end a session on the floor without dropping the robot. After it only a power cycle starts the robot again.
// The same happens AT ONCE, from anything, when any two buttons are pressed together - the emergency stop.
//
// STRAIGHT_LEGS: every joint to zero - the legs straight and vertical, each foot right under its hip; the body rises by 20 mm.
// For checking the zeros (in the air or on the floor) and for weighing the robot: on straight legs the drives carry next to no torque.
// OK on another item bends the knees back to the stand pose first.
//
// LEG_CALIBRATION: on the floor only (it refuses a robot that does not carry its weight). Every foot in turn is lifted and lowered slowly
// until the floor takes it, a few rounds on a few places, the robot turning by 30 deg between them; ends with the leg length trims
// applied and the line for robot_wiring.cpp in the log (see RobotDog/leg_calibration.h). About 6 minutes with the defaults.
// OK on another item finishes the step it is in first; the two buttons stop it at once, as anything else.
//
// ZERO_CALIBRATION: on a stand, the body LEVEL, the feet in the air. The legs straight, every drive of every leg is swept slowly +-10 deg
// around its zero, first as it is, then - the status line says "fix 1.0 kg to each foot, OK" - with a weight fixed to every foot, its
// centre of mass on the line of the shin (OK on this same item when they are on). The currents say where each joint truly points down;
// the log ends with the angle addons for robot_wiring.cpp, the screen with a table of the corrections (see RobotDog/zero_calibration.h).
// About 2 minutes.
// OK on another item (or the long press) brings the legs back to the stand pose at once, without results.
//
// The gaits are the three safe presets (gait_generator.cpp, makeGaitParams()): duty 0.94, the body moves only while all four feet are down,
// the stand height, short steps, the body centred on the centre of mass (RobotDogConfig::com_x_mm). In the simulator: the centre of mass
// at least ~38 mm inside the support polygon at every moment, start and stop included (~33 mm with it 10 mm behind where the firmware
// puts it), gravity feed-forward up to ~7 N*m on the most loaded hip for a moment, ~3.6 N*m RMS.
// The cycles below are with SAFE_SWAY_SLOWDOWN = 2 (dog_consts.h; it slows the body shift, not the swings), at 1: 6 / 8 / 6 s.
//   MARCH_SAFE - stepping in place, 9.6 s cycle. Start with this one.
//   WALK_SAFE  - forward, 1.0 cm/s, 9.6 s cycle (10 cm a cycle). Full speed after the first 2 cycles, the stop takes ~2.5 cycles.
//   WALK_MAX   - forward, 15 cm a cycle (1.6 cm/s), 9.6 s cycle, the body 3 mm lower: the rear knees up to ~7.3 N*m on the robot,
//                just under the knee limit (7.5 N*m, RobotDogConfig). With a hand ready to catch the robot.
//   WALK_FAST  - a burst: speeds up, 2 cycles at 5 cm/s (10 cm a 2.0 s cycle, 0.2 s swings), slows down and stops in HOLD by itself,
//                ~11.5 s and ~30 cm in all. Not statically stable all the time (gait_generator.cpp) - with a hand ready to catch the robot at first.
//
// Taken out of the menu 2026-11-20 (the types stay, for the tests): CRAWL_SAFE and CRAWL_LOW. crawl-low's rear knees need
// ~8...8.5 N*m, and the knee belts skip at ~8 (three times on 2026-11-17/20); now the knees stop at 7.5 (RobotDogConfig).
//
// Left out on purpose:
//   SIMPLE_JUMPING          - its profiles are tuned for a -300 mm stand; from -338 the push target (-388 mm) is out of reach
//                             and the jump refuses to start. Put it back once the profiles are retuned.
//   the other gaits     - CRAWL1..4, WALK1..4, TROT, GALLOP need 10-14 N*m at the hips and knees of the 22 kg robot (the drives give 9).
//   GOAL_POINTS             - moves one leg only: a bench test, not a robot mode.
#define APP_MENU_LIE_DOWN  { RobotMovingMode::HOLD, DogGaitType::CUSTOM, AppMenuAction::LIE_DOWN }

#define APP_MENU_ITEMS                                                    \
  {                                                                       \
    { RobotMovingMode::HOLD,                   DogGaitType::CUSTOM     }, \
    { RobotMovingMode::STRAIGHT_LEGS,          DogGaitType::CUSTOM     }, \
    { RobotMovingMode::LEG_CALIBRATION,        DogGaitType::CUSTOM     }, \
    { RobotMovingMode::ZERO_CALIBRATION,       DogGaitType::CUSTOM     }, \
    { RobotMovingMode::SLOW_SQUAT,             DogGaitType::CUSTOM     }, \
    { RobotMovingMode::PHASE_BASED_PARAMETRIC, DogGaitType::MARCH_SAFE }, \
    { RobotMovingMode::PHASE_BASED_PARAMETRIC, DogGaitType::WALK_SAFE  }, \
    { RobotMovingMode::PHASE_BASED_PARAMETRIC, DogGaitType::WALK_MAX   }, \
    { RobotMovingMode::PHASE_BASED_PARAMETRIC, DogGaitType::WALK_FAST  }, \
    APP_MENU_LIE_DOWN,                                                    \
  }

// The menu once the robot has stopped (lain down or a fault) and the body is down: none of the items above can start any more,
// so Left / Right / OK step through these instead.
//   "Release drives (USB)" - the STM32 stops talking to the drives altogether: no IDLE repeated every 250 ms, no current or voltage polls.
//                            For odrivetool over USB (closed loop, slow_sweep). The status line says RELEASED; the battery is not watched.
//   "Drives: keep IDLE"    - back to watching: IDLE to every drive at once, repeated until each confirms it.
// Two buttons together while released do the same as "keep IDLE" - whatever odrivetool is doing with the drives at that moment.
#define APP_STOPPED_MENU_ITEMS                                                         \
  {                                                                                    \
    { RobotMovingMode::HOLD, DogGaitType::CUSTOM, AppMenuAction::RELEASE_DRIVES   },   \
    { RobotMovingMode::HOLD, DogGaitType::CUSTOM, AppMenuAction::KEEP_DRIVES_IDLE },   \
  }


// The legs that take part. A leg set to 0 is left alone completely - its three drives are never addressed, it may not even be connected:
// for bench work with one leg on the rig or a pair on a stand. The start-up, the menu and the guards work as usual for the legs that are on
// (each leg's CAN ids, zeros and directions come from robot_wiring.cpp either way). All four = 1 for a robot that stands on the floor.
#define APP_LEG_FL_ENABLED  1
#define APP_LEG_FR_ENABLED  1
#define APP_LEG_RL_ENABLED  1
#define APP_LEG_RR_ENABLED  1


// ============================================================================================ bench shortcuts
// Stop right after init(): every drive disarmed, the main loop never starts. For odrivetool dumps of a freshly initialized robot.
#define APP_HALT_AFTER_INIT        0

// CAN line diagnostics INSTEAD of the robot: controller state, transceiver RX activity, a read-only probe to node 2 on each bus.
// Motors are never commanded. Loops forever.
#define APP_CAN_DIAGNOSTICS_ONLY   0

// The motor bench tests (one drive on the bench, the joint sweep) are chosen in TestMotors/test_motors_config.h;
// when and how they run - Diagnostics/bench_tests.cpp.


// ============================================================================================ telemetry (UART)
#define APP_LOG_TRACE       1  // "T,..." rows: all 12 motors every 20 / 40 / 80 ms, depending on the log UART baud
#define APP_LOG_IQ_PEAKS    1  // per-second peak |Iq| of every joint

// "T,..." rows for every N-th snapshot only (the Iq peaks and the load still see every snapshot). 2026-11-20: at 460800 baud the
// trace is 40 ms = ~19 kB/s, and the terminal received ~8 kB/s of it: bursts of ~0.4 s, then ~0.4 s missing, and once 1.3 s
// missing exactly where the belts skipped. The firmware dropped nothing (it would say "[log: N bytes dropped]") - the bytes were
// lost between the UART and the file. 2 = a row set every 80 ms (~9.5 kB/s); 3 = 120 ms (~6.5 kB/s). Raise it while holes remain.
// seq still counts every snapshot: rows normally step by N, a bigger step = lost rows.
// 2026-11-20 19:08: with 2 about 80 % of the rows arrived (the link takes ~7.5 kB/s) - so 3.
#define APP_LOG_TRACE_EVERY 3
#define APP_LOG_BUS_ERRORS  1  // FDCAN error counters every 3 s
#define APP_LOG_BATTERY     1  // "V,..." row once a second: the bus voltage as one hip drive on each CAN bus measures it
#define APP_LOG_MOTOR_LOAD  1  // "L,..." row every 5 s: the load of all 12 drives, % of their continuous torque


// ============================================================================================ guards
// They work with or without the logs above. See Guards/battery_guard.h and Guards/motor_load_guard.h.

// ---- battery: 10 LiFePO4 cells in series. The working plateau is ~3.2 V per cell; below ~3.1 V the voltage starts to fall fast.
// The voltage is the lower of what two drives measure, and a level counts once it has stayed below for APP_BATTERY_CONFIRM_MS.
// Both levels latch until power-off. 0 = that level is off.
//   LOW      - the robot finishes its steps and holds; only HOLD and "Lie down" work.
//   CRITICAL - the robot lies down by itself and releases the drives, before the BMS cuts the power and drops it.
// The BMS watches every CELL, the guard only their sum: CRITICAL must stay well above 10 x the BMS cell cut-off
// (a weak cell gets there first). Compare the "V" rows with a multimeter once - the drives are not calibrated voltmeters.
#define APP_BATTERY_LOW_V        30.5f  // 3.05 V per cell: about the last 10 %
#define APP_BATTERY_CRITICAL_V   29.5f  // 2.95 V per cell: the last few %
#define APP_BATTERY_CONFIRM_MS   3000   // a load peak shorter than this does not count

// ---- motor load: RMS torque of every drive over the window, relative to its continuous torque (RobotDogConfig: 5 N*m hip and knee,
// 6 N*m abduction). 1.0 = on average at the continuous rating. In the simulator standing is ~0.57 on the hips and knees and the safe
// gaits ~0.70; a joint well above its neighbours carries more than its share, or something binds.
#define APP_MOTOR_LOAD_WINDOW_S  60.0f
#define APP_MOTOR_LOAD_WARN      1.00f  // an error line in the log and on the screen, every 15 s while it lasts. 0 = off
#define APP_MOTOR_LOAD_LIE_DOWN  0.0f   // at this load the robot lies down by itself. 0 = off: look at the real "L" rows first, then e.g. 1.3


// ============================================================================================ main loop
#define APP_LOOP_PERIOD_US   2000  // 500 Hz control
#define APP_LOOP_MAX_DT_US  20000  // a longer tick is logged and clamped
