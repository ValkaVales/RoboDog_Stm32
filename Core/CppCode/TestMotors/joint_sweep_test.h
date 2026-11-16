#pragma once

#include "RobotDog/robot_dog.h"
#include "RobotDog/legs_joint_ramp.h"
#include "App/OperatorUI/operator_ui.h"


struct JointSweepParams
{
  // Every joint turns around this far before its soft limit (RobotDogConfig: the limits of THAT leg - front and rear hips,
  // left and right abductions differ).
  Real margin_deg = 10.0f;

  // ... and the abduction no further than this from zero, whatever its limits: the range the old tests used.
  // At its full range the leg ends up almost horizontal, sideways. 0 = to the limits.
  Real abduction_max_deg = 40.0f;

  Real speed_deg_s = 60.0f; // the peak speed of the joint that is being swept
  u32  pause_ms    = 700;   // at each end of the range, before the angles are measured
  int  rounds      = 1;     // how many times the whole sequence runs

  // A joint further than this from its command for longer than that has hit something: everything is released.
  // (Merely following the ramp, a joint lags by speed / position gain - about 3 deg at 60 deg/s.)
  Real blocked_error_deg = 10.0f;
  u32  blocked_ms        = 200;
};


// Every joint of the enabled legs through its range - what ThreeMotorsTest::runTests() and TwoLegsTest::runTests() did,
// for any set of legs and with nothing of its own: the wiring, the zeros and the limits are the robot's.
//
//   the stand pose -> all joints at zero
//   abduction: to the lower end, to the upper end, back to zero     (hip and knee stay at zero)
//   hip:       the same                                             (the knee stays straight)
//   knee:      the same
//   -> the stand pose
//
// All enabled legs move together, in joint space (LegsJointRamp). At each end of a range the measured angles are logged
// next to the commanded ones: a wrong zero, a wrong direction or a joint that does not get there shows up as a number.
//
// The legs MUST BE IN THE AIR. The test watches the drives the way the robot's own loop does, plus a joint that stops following;
// on any of that, or on two buttons held together, it releases every drive at once (RobotDog::abortNow()).
class JointSweepTest
{
private:
  RobotDog&   robot;
  OperatorUI& ui;

  JointSweepParams params;

  LegsArray     legs;
  LegsJointRamp ramp;

  u32 blocked_since_ms = 0; // 0 = every joint follows

public:
  JointSweepTest( RobotDog& robot, OperatorUI& ui, JointSweepParams const& params = JointSweepParams() );

  // Call after a successful RobotDog::init(), before the control loop. Blocks until the sequence is over.
  // true  = done, the legs are back at the stand pose;
  // false = stopped, the drives are released and the robot is faulted (the cause is in RobotDog::lastError()).
  bool run();

private:
  bool moveAll( phys::JointAngles const targets[LEGS_COUNT] );
  bool sweepJoint( int joint );
  bool pause( u32 ms );
  bool serviceTick(); // one 2 ms step of waiting: the drives, the buttons, the screen. false = aborted
  bool abort( char const* why );
  void report( int joint, char const* where ) const;

  static double seconds() { return HAL_GetTick() * 0.001; }
};
