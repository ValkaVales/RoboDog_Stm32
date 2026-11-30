#pragma once

#include "Display/UI/graphics_include.h"
#include "RobotDog/zero_calibration.h"


// The results of the zero calibration (RobotDog/zero_calibration.h), once they are in: what to add to every drive's angle addon.
//
//     0  ZERO CAL                    deg       title
//    36        Abd    Hip    Knee              the drives
//    60   FL  +0.42  -1.20  +0.05              the corrections: green < 0.3, yellow < 1, orange more, red -- = not to be used
//    84   FR  ...
//   108   RL  ...
//   132   RR  ...
//   164  seen kg: FL 0.92 FR 0.91 RL 0.94 RR 0.93      the weight each leg's currents saw (the mean of its three drives)
//   177  noise up to +-0.08 deg
//   201  new addon = in use + this; the lines: UART
//   214  the body must have been level
//   227  any button: back
//
// Owned by App. It runs while the control loop runs, so it draws like the operator screen: one piece per update(), at most every
// MIN_DRAW_INTERVAL_MS (the clear of the whole screen is the one slow piece). The operator screen is paused meanwhile
// (OperatorUI::pauseDrawing()); a button brings it back, and then this one stops by itself (App checks).
class ZeroCalScreen
{
private:
  static const u32 MIN_DRAW_INTERVAL_MS = 30;

  MyGraphics& gr;

  ZeroCalibrationController::Result res[LEGS_COUNT][ZeroCalibrationController::JOINTS];
  Real weight_kg = 1.0f;

  int piece  = -1;   // the next piece to draw; -1 = nothing to draw
  u32 last_draw_ms = 0;

public:
  explicit ZeroCalScreen( MyGraphics& gr );

  // Takes a copy of the results and starts drawing them from scratch.
  void begin( ZeroCalibrationController const& cal );

  // From the main loop, every tick, while the operator screen is paused: draws at most one piece.
  void update( u32 now_ms );

  void stop() { piece = -1; }
  bool isDrawing() const { return piece >= 0; }

private:
  bool drawPiece( int k ); // false = there is no such piece: done
  void drawRow( int leg );
  void line( i16 y, char const* s, MyColor color );
  void text( i16 x, i16 y, char const* s, MyFont font, MyColor color );
};
