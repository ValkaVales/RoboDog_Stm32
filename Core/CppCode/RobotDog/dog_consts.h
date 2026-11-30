#pragma once

#include <zygo/core/types.h>

using namespace zygo;


constexpr int LEGS_COUNT          = 4;
constexpr int JOINTS_IN_ONE_LEG   = 3;
constexpr int JOINTS_COUNT        = LEGS_COUNT * JOINTS_IN_ONE_LEG;

constexpr u32 MAX_ENCODER_AGE_MS   = 100;
constexpr u32 MAX_HEARTBEAT_AGE_MS = 350;

// How long the control loop may fail to hand a position target to the CAN layer (TX FIFO full) before that counts as a fault.
// The loop sends every 2 ms, so one busy moment on the bus used to disarm the whole robot at once, while the feedback side
// tolerates 100 ms of silence. Kept well below MAX_ENCODER_AGE_MS: a bus that is really dead still faults on the feedback first or right after.
constexpr u32 MAX_COMMAND_TX_GAP_MS = 40;

// Leg length trims (RobotDogSetup::leg_length_trim_mm, the leg calibration): what is plausible.
// The zeros of a plumb-line calibration are worth a few millimetres; more than this is a mistyped value or a broken leg.
constexpr Real MAX_LEG_LENGTH_TRIM_MM = 10.0f;

// How far the body moves away from a lifted foot - in the safe gaits (march, crawl-s, walk-s) and in the leg calibration.
// Counted from the centre of mass (RobotDogConfig::com_x_mm / com_y_mm): the gaits and the calibration stand the body centred on it.
// The centre of mass then stays inside the triangle of the other three feet by ~0.86 mm for every mm of the sideways shift and
// ~0.51 mm for every mm of the forward one (the support diagonal is long and slanted). The sideways shift does not unload the
// heaviest leg of the three (that is set by the forward shift); it only sets how much the third one keeps - the reserve against
// tipping onto the lifted foot.
// 15 mm sideways was tried (2026-11-18) and given up on the robot (2026-11-19): a slowly lifted leg let the body tip onto it.
// The numbers for it, quasi-static simulation, the centre of mass inside the triangle by
//   march and leg calibration ~28 mm (35 mm sideways: 45); crawl-s and walk-s ~27 mm while walking, ~16...18 mm at the worst moment
//   of a stop (the feet stop wherever they are in their stride, then step to neutral one by one);
//   with the centre of mass 10 mm off where the firmware thinks: ~20 mm in the march, ~18 mm walking, 7...10 mm at the worst stop.
// Below ~10 mm sideways the walking gaits keep only a few mm with such an error.
// The price: the closer the centre of mass to the support diagonal, the more of the weight its two legs share. Peak gravity torque,
// hip / knee, N*m, 35 -> 25 -> 20 -> 15 mm sideways: march 6.3/6.1 -> 6.4/6.2 -> 6.5/6.2 -> 6.7/6.4,
// crawl-s and walk-s 6.4/6.0 -> 7.2/6.6 -> 7.6/6.9 -> 8.0/7.3 (RMS 3.4 -> 3.8). The knee belts skipped at ~8 N*m peaks (2026-11-17).
constexpr Real SAFE_SWAY_LATERAL_M      = 0.035;
constexpr Real SAFE_SWAY_LONGITUDINAL_M = 0.030;

// How much longer the body takes over that shift in the safe gaits. It moves only while all four feet are down (the windows between
// the swings), so this stretches those windows and nothing else: the swings keep their time, the legs move as fast as before.
// The acceleration of the body falls a little faster than with the square (the sway also holds still a moment around every swing):
//   1:   period 6 s (crawl-s 8 s), body acceleration sideways 0.40 m/s^2, fore-aft 0.80 m/s^2 (crawl-s 0.22 / 0.45);
//   2:   period 9.6 s (crawl-s 12.8 s), sideways 0.09, fore-aft 0.17 m/s^2 (crawl-s 0.05 / 0.10) - about 4.6 times less.
// The walking speed falls with the period: walk-s 1.0 -> 0.63 cm/s, crawl-s 0.5 -> 0.31 cm/s (the strides for com_x -20 mm, gait_generator.cpp).
// The leg calibration has its own, already slower shift (1.5 s, LegCalibrationController).
constexpr Real SAFE_SWAY_SLOWDOWN = 2.0;


enum class DogLegId
{
  FrontLeft   = 0,
  FrontRight  = 1,
  RearLeft    = 2,
  RearRight   = 3
};

enum class RobotMovingMode
{
  HOLD, // stay in startup stand (commissioning-safe mode)
  GOAL_POINTS,
  PHASE_BASED_PARAMETRIC,
  SIMPLE_JUMPING,
  SLOW_SQUAT, // slow squats on all legs: a load test of the joints on the real robot
  STRAIGHT_LEGS, // every joint at zero: the legs straight and vertical. For checking the zeros and for weighing the robot.
  LEG_CALIBRATION, // on the floor: every foot lifted and put down slowly, a few times, on a few places - finds the leg length trims.
  ZERO_CALIBRATION, // on a stand, the feet in the air, a weight on every foot: finds the zero of every drive (zero_calibration.h).
};


char const* modeName( RobotMovingMode mode );

