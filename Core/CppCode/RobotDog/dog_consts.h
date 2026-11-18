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
// The centre of mass then stays inside the triangle of the other three feet by ~0.86 mm for every mm of the sideways shift and
// ~0.51 mm for every mm of the forward one (the support diagonal is long and slanted). The sideways shift does not unload the
// heaviest leg of the three (that is set by the forward shift); it only sets how much the third one keeps - the reserve against
// tipping onto the lifted foot.
// The minimum tried (2026-11-18, was 35 mm): 15 mm sideways. Quasi-static simulation, the centre of mass inside the triangle by
//   march and leg calibration ~28 mm (35 mm sideways: 45), crawl-s and walk-s ~19 mm (35: 36);
//   with the centre of mass 10 mm off where the firmware thinks: down to ~20 mm in the march, ~10 mm in crawl-s / walk-s.
// Below ~10 mm sideways the walking gaits keep only a few mm with such an error.
// The price: the closer the centre of mass to the support diagonal, the more of the weight its two legs share. Peak gravity torque,
// hip / knee, N*m, 35 -> 25 -> 20 -> 15 mm sideways: march 6.3/6.1 -> 6.4/6.2 -> 6.5/6.2 -> 6.7/6.4,
// crawl-s and walk-s 6.4/6.0 -> 7.2/6.6 -> 7.6/6.9 -> 8.0/7.3 (RMS 3.4 -> 3.8). The knee belts skipped at ~8 N*m peaks (2026-11-17).
constexpr Real SAFE_SWAY_LATERAL_M      = 0.015;
constexpr Real SAFE_SWAY_LONGITUDINAL_M = 0.030;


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
};


char const* modeName( RobotMovingMode mode );

