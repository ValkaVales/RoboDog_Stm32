#pragma once

#include "Display/UI/graphics_include.h"
#include "RobotDog/init_progress.h"
#include "RobotDog/dog_consts.h"


// The start-up screen: the robot seen from above, the front up - the body, four legs, three drives on each (A abduction, H hip, K knee),
// every drive a square in the colour of its state. RobotDog::init() reports to it drive by drive (InitProgress), and it draws at once:
// only what has changed, a few milliseconds of SPI each.
//
//     0  INIT 3/6                            title (INIT OK / INIT FAILED at the end)
//    32  abduction index search              the stage
//    60     FL [K][H][A]|front|[A][H][K] FR  the robot
//           RL [K][H][A]|     |[A][H][K] RR
//   201  # wait  # now  # ok  # failed  # off   legend           (failed: "any button: error list")
//   214  FL Knee: reset                      what is going on
//   227  FL Knee: closed loop timeout        why it stopped (red)
// Both lines in the screen's short form (UI/screen_text.h); the log has the full names, with the bus and the node.
//
// Owned by App; begin() clears the whole screen and draws it, the operator screen comes back after init() (OperatorUI::pauseDrawing()).
class InitScreen : public InitProgress
{
private:
  MyGraphics& gr;
  InitMotorState shown[LEGS_COUNT][3];
  int  stage_number = 0, stage_count = 0;
  char stage_title[30] = "";

public:
  explicit InitScreen( MyGraphics& gr );

  void begin(); // the whole screen: background, title, the robot with every drive waiting, the legend

  // InitProgress
  virtual void stage( int number, int count, char const* title ) override;
  virtual void motor( int leg, int joint, InitMotorState state ) override;
  virtual void note ( char const* text ) override;
  virtual void error( char const* text ) override;
  virtual void finished( bool ok ) override;

private:
  void drawBody();
  void drawLeg( int leg );
  void drawMotor( int leg, int joint );
  void drawLegend();
  void drawTitle( char const* text, MyColor color );
  void drawStage( MyColor color );
  void drawLine( i16 y, char const* text, MyColor color ); // one FONT_7_10 line across the screen, cleared first
  void text( i16 x, i16 y, char const* s, MyFont font, MyColor color, MyColor bk );

  static void motorBox( int leg, int joint, i16& x, i16& y ); // top-left corner of the drive's square
};
