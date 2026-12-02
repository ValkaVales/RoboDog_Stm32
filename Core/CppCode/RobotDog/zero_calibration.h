#pragma once

#include "legs_joint_ramp.h"
#include <zygo/math/vector/vec3.h>

using namespace zygo;


// Finds the zero of every drive - the angle it reads when its link really hangs straight down - with the robot on a stand,
// the feet in the air and a weight fixed to every foot. Prints the angle addons for robot_wiring.cpp.
//
// Why not simply let the legs hang in IDLE: near the vertical a 1 kg weight turns a hip by ~0.04 N*m per degree, a knee by ~0.02,
// and the gearbox, the belt and the printed abduction planetary hold more than that by friction alone - a released leg stays
// a few degrees from where gravity wants it, wherever it was let go. So the drives keep the legs in position control and the
// gravity is measured as a TORQUE instead, along a slow sweep:
//
//   - the legs straight (all joints at their presumed zeros), every drive goes from -sweep_deg to +sweep_deg around its zero and back,
//     at speed_deg_s, all four legs together: first the abductions, then the hips and the knees together - the whole straight leg
//     swings about the hip like a rod; angle and drive torque are taken all the way;
//   - the torque a weight puts on a joint is W * arm * sin(angle - zero). Fitted against sin and cos of the angle, with one more term
//     for the direction of travel, the way up and the way down cancel the friction (it always pushes against the motion);
//   - all of it twice: first WITHOUT the weights, then (the robot asks, OK) WITH them. The difference is the weights alone. What the leg's
//     own mass does - its centre of mass is not on the line hip-knee-foot, and the abduction carries both motors off to the side -
//     drops out, and so do the cogging, the ripple of the gearbox and the current sensor's offset: they are there in both passes, the same.
//     What is left crosses zero exactly where the weight's centre of mass is right below the joint axis.
//
// The knee drive turns the shin's ABSOLUTE angle (a2 = q1 + q2: its motor sits on the body, the belt runs 1:1), so a weight on the shin
// gives the hip drive W * thigh * sin(a1) - its force reaches the thigh at the knee, wherever on the shin it hangs - and the knee drive
// W * (its distance from the knee) * sin(a2 - its direction): each independent of the other joint. With the straight leg swinging as a whole
// the belt does not move against the thigh either (its pulleys turn together): no belt friction in the hip's and the knee's torques.
//
// WHERE the weight is: its centre of mass must be on the line of the shin (knee - centre of the foot), carried on past the foot -
// a weight fixed to the end of the foot, or hung from a loop around the round foot (a string around a smooth ball pulls through its centre).
// Every millimetre its centre of mass is off that line, sideways or fore and aft, tilts what the knee or the abduction sees:
// ~0.24 deg per mm on the knee, ~0.12 on the abduction (a weight 7.5 cm past the end of the foot). The hips do not care.
// To cancel a crooked mount: a second run with every weight turned 180 deg about the shin, and the mean of the two.
// The mass itself hardly matters: weight_kg and the distances below only check that the currents saw what hangs there.
//
// The body must be LEVEL on the stand (a spirit level on the body itself): every zero is found against gravity, so a body tilted by a degree
// gives every hip (pitch) or every abduction (roll) a degree too. Nothing here can tell the two apart.
//
// About 2 minutes: ~50 s per pass and the time to fix the weights.
struct ZeroCalibrationParams
{
  Real sweep_deg         = 10.0f;  // every joint from -sweep_deg to +sweep_deg around its zero
  Real speed_deg_s       = 2.0f;   // along the sweep
  Real knee_bend_deg     = 0.0f;   // the knee bent by this (relative) all the time; 0 = the leg straight. At most sweep_deg / 2:
                                   // the hip and the knee swing together, so each is swept around b/2 off its zero
  Real edge_deg          = 1.0f;   // the first and the last degree of every sweep are not used: the drive is still catching up
  Real dwell_s           = 1.0f;   // at each end of a sweep
  Real settle_s          = 4.0f;   // after OK with the weights on: they stop swinging
  Real move_speed_deg_s  = 20.0f;  // between the sweeps
  Real weight_kg         = 1.0f;   // the mass fixed to every foot: what the currents must see, within weight_tolerance
  Real weight_tolerance  = 0.30f;
  // What each kind of drive sees of the weight, as a fraction of what the levers below and its Kt say - measured, not modelled:
  // the mean of 7 runs (1-2 Dec 2026, the same 1 kg weights, every leg; spread +-0.06...0.11). The weight it saw is divided by this.
  //   abduction 1.30 - all four see 1.23...1.42 kg: the LA8308's torque per ampere is lower than 0.83 (KT_ABDUCTION, from KV90);
  //   hip       1.09 - the standard GIMs (FL, FR) see 1.00, the high-torque ones (RL, RR) 1.17: KT_GIM_HIGHTORQUE is a little high;
  //   knee      0.78 - the same standard GIM as the front hips, yet 0.78: the weights' centre of mass is closer to the knee than
  //                    weight_beyond_foot_end_m says (~25 mm past the end of the foot would fit), or the knee's Kt differs.
  // Friction it is not: a term for friction that grows with the load, fitted to the same runs, comes out near zero on every drive.
  Real seen_scale[3]     = { 1.30f, 1.09f, 0.78f }; // abduction, hip, knee
  Real weight_beyond_foot_end_m = 0.075f; // its centre of mass this far past the END of the foot, on the line of the shin
  Real foot_radius_m     = 0.028f;  // the foot ball (the kinematics' foot point is its centre): RobotDogConfig::foot_radius_mm
  Real max_air_torque_nm = 1.5f;   // more than this on a hip or a knee before the first pass: the feet are not in the air
  Real max_follow_err_deg = 6.0f;  // a joint further than this from its command for max_follow_s: it is blocked (a weight on the floor?)
  Real max_follow_s      = 0.5f;
};


class ZeroCalibrationController
{
public:
  static const int JOINTS = 3; // 0 abduction, 1 hip, 2 knee - the DRIVES (actuator angles a0, a1, a2)
  static const int GROUPS = 2; // what is swept at a time: 0 the abductions, 1 the hips and the knees together

  struct Result
  {
    bool measured  = false;  // enough data for a number
    bool valid     = false;  // ... and the weight it saw is plausible
    Real zero_deg  = 0.0f;   // what the drive reads (as a joint angle, deg) when its link truly points down
    Real sigma_deg = 0.0f;   // the noise of that number (one sigma); not the systematic errors (a tilted body)
    Real weight_kg = 0.0f;   // the weight it saw, from its torque and its Kt
  };

private:
  // Least squares of a drive's torque y against angle a and direction d (+1 up, -1 down):  y = P sin(a) + Q cos(a) + F d.
  // Over +-10 deg cos(a) is all but a constant: Q also takes up any offset of the torque reading (the same in both passes).
  struct SineFit
  {
    double n = 0, n_new = 0;               // samples taken, and how many of them were new readings (Iq comes in every ~24 ms)
    double m[3][3] = {};                   // normal matrix, rows / columns: sin, cos, d
    double b[3]    = {};
    double yy      = 0;
    Real   last_y  = 0.0f;

    void reset() { *this = SineFit(); }
    void add( double angle_rad, double dir, Real y );
    // false = too few samples or a degenerate sweep. out_cov: the covariance of (P, Q), already widened for the repeated readings.
    bool solve( double out_pq[2], double out_cov[2][2] ) const;
  };

  enum class Phase : u8
  {
    IDLE,
    FADE,                 // waiting for the gravity feed-forward to leave (RobotDog fades it out in this mode)
    TO_START,             // to the start of the next sweep (LegsJointRamp)
    DWELL_LOW, UP, DWELL_HIGH, DOWN,
    TO_WAIT,              // after the first pass: to the pose where the weights are hung
    WAIT_WEIGHTS,         // ... until confirmWeights() (OK on the menu item)
    SETTLE,               // the weights stop swinging
    TO_STAND,             // the end, or a stop: back to the stand pose
    DONE
  };

  LegsArray legs;
  ZeroCalibrationParams params;

  phys::JointAngles stand_q[LEGS_COUNT];   // the stand pose of every leg, where start() found it: where it ends

  Phase  phase = Phase::IDLE;
  double phase_start_s = 0.0;
  int    pass  = 0;                        // 0 without the weights, 1 with them
  int    group = 0;                        // what is being swept: 0 the abductions, 1 the hips and the knees (GROUPS)
  bool   stop_requested = false;
  bool   aborted        = false;           // it stopped short (asked to, or something was wrong): no results
  double follow_bad_since_s[LEGS_COUNT];   // a joint far from its command since then; < 0 = it is not

  LegsJointRamp ramp;

  SineFit fit[LEGS_COUNT][JOINTS][2];
  Result  results[LEGS_COUNT][JOINTS];
  int     results_version = 0;             // grows when a new set of results is ready

  char    status_text[32] = "";            // for the operator screen's status line: progress, or what to do
  int     status_version  = 0;
  int     shown_percent   = -1;

public:
  ZeroCalibrationController(
      RobotDog_Leg& leg_fl
    , RobotDog_Leg& leg_fr
    , RobotDog_Leg& leg_rl
    , RobotDog_Leg& leg_rr
  );

  // From the stand pose (stand_pos: the same local foot point for every leg, m), the feet in the air.
  // False = refused (no active leg, a pose of the sweeps outside the joint limits); it has said why.
  bool start( Vector3 const& stand_pos, double time, ZeroCalibrationParams const& p = ZeroCalibrationParams() );

  // OK on the menu item while it waits: the weights are on, the second pass starts. True if it was waiting.
  bool confirmWeights( double time );

  // Back to the stand pose from wherever it is, at once (the robot is in the air: nothing to finish first). No results.
  void requestStop() { stop_requested = true; }

  // false = could not command the legs: the caller stops the robot.
  bool update( double time );

  bool isRunning       () const { return phase != Phase::IDLE && phase != Phase::DONE; }
  bool isFinished      () const { return phase == Phase::DONE; }   // every leg back at the stand pose
  bool isWaitingWeights() const { return phase == Phase::WAIT_WEIGHTS; }

  Result const& result( int leg, int joint ) const { return results[leg][joint]; }
  int  resultsVersion() const { return results_version; }
  Real weightKg      () const { return params.weight_kg; }

  // "" = nothing to say. Changes rarely (a few times a second at most): statusVersion() tells when.
  char const* statusText   () const { return status_text; }
  int         statusVersion() const { return status_version; }

private:
  void setPhase( Phase p, double time );
  double phaseT( double time ) const { return time - phase_start_s; }

  Real sweepTime() const;                             // one way, s
  Real commandedSweepDeg( double time ) const;        // UP / DOWN: where the swept drive is commanded now

  bool checkPoses() const;                            // every pose of every sweep inside the joint limits (start())
  bool beginMove( phys::JointAngles const targets[LEGS_COUNT], double time ); // a ramp of all active legs
  bool commandSweep( Real s_deg );                    // all active legs to legPose( group, s_deg ): the sweep in progress
  void collect( Real s_deg, double dir, double time );
  bool checkInAir();                                  // the first dwell: false = the feet are not in the air (it has said so)
  void compute();
  void report() const;
  void abort( char const* why );                      // back to the stand, no results - not a fault; why = nullptr: said already
  void setStatus( char const* fmt, ... );
  void updateProgress( double time );

  Real arm( RobotDog_Leg const& leg, int joint, phys::JointAngles const& at_q ) const; // m: the weight's lever about that drive
};
