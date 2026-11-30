#pragma once

#include "legs_joint_ramp.h"
#include <zygo/math/vector/vec3.h>

using namespace zygo;


// Finds the zero of every drive - the angle it reads when its link really hangs straight down - with the robot on a stand,
// the feet in the air and a weight hung from every foot. Prints the angle addons for robot_wiring.cpp.
//
// Why not simply let the legs hang in IDLE: near the vertical a 1 kg weight turns a hip by ~0.04 N*m per degree, a knee by ~0.02,
// and the gearbox, the belt and the printed abduction planetary hold more than that by friction alone - a released leg stays
// a few degrees from where gravity wants it, wherever it was let go. So the drives keep the legs in position control and the
// gravity is measured as a TORQUE instead, along a slow sweep:
//
//   - every joint of the legs goes from -sweep_deg to +sweep_deg around its zero and back, at speed_deg_s, all four legs together,
//     one kind of joint at a time (the abductions, then the hips, then the knees); angle and drive torque are taken all the way;
//   - the torque a weight puts on a joint is W * arm * sin(angle - zero). Fitted against sin and cos of the angle, with one more term
//     for the direction of travel, the way up and the way down cancel the friction (it always pushes against the motion);
//   - all of it twice: first WITHOUT the weights, then (the robot asks, OK) WITH them. The difference is the weights alone. What the leg's
//     own mass does - its centre of mass is not on the line hip-knee-foot, and the abduction carries both motors off to the side -
//     drops out, and so do the cogging, the ripple of the gearbox and the current sensor's offset: they are there in both passes, the same.
//     What is left crosses zero exactly where the weight's line passes through the joint axis: where the joint truly points down.
//
// The weight must hang from the CENTRE of the foot. A loop of string around a round foot does that by itself: a string pulled
// around a smooth ball pulls through its centre. Its mass hardly matters (the check below expects weight_kg), only that it hangs free.
//
// The knee drive turns the shin's ABSOLUTE angle (a2 = q1 + q2: its motor sits on the body, the belt runs 1:1), so a weight on the foot
// gives the hip drive W * thigh * sin(a1) and the knee drive W * shin * sin(a2), each independent of the other joint. So the hip is
// swept with the shin held bent forward, the knee with the thigh held bent back: the knee stays bent by at least knee_bend_deg all the time.
//
// The body must be LEVEL on the stand (a spirit level on the body itself): every zero is found against gravity, so a body tilted by a degree
// gives every hip (pitch) or every abduction (roll) a degree too. Nothing here can tell the two apart.
//
// About 2.5 minutes: ~75 s per pass and the time to hang the weights.
struct ZeroCalibrationParams
{
  Real sweep_deg         = 10.0f;  // every joint from -sweep_deg to +sweep_deg around its zero
  Real speed_deg_s       = 2.0f;   // along the sweep
  Real knee_bend_deg     = 10.0f;  // the knee is never straighter than this (relative bend) while a hip or a knee is swept
  Real edge_deg          = 1.0f;   // the first and the last degree of every sweep are not used: the drive is still catching up
  Real dwell_s           = 1.0f;   // at each end of a sweep
  Real settle_s          = 4.0f;   // after OK with the weights on: they stop swinging
  Real move_speed_deg_s  = 20.0f;  // between the sweeps
  Real weight_kg         = 1.0f;   // the mass hung from every foot: what the currents must see, within weight_tolerance
  Real weight_tolerance  = 0.35f;
  Real max_air_torque_nm = 1.5f;   // more than this on a hip or a knee before the first pass: the feet are not in the air
  Real max_follow_err_deg = 6.0f;  // a joint further than this from its command for max_follow_s: it is blocked (a weight on the floor?)
  Real max_follow_s      = 0.5f;
};


class ZeroCalibrationController
{
public:
  static const int JOINTS = 3; // 0 abduction, 1 hip, 2 knee - the DRIVES (actuator angles a0, a1, a2)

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
  int    group = 0;                        // the drive being swept: 0 abduction, 1 hip, 2 knee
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

  static Real arm( RobotDog_Leg const& leg, int joint, phys::JointAngles const& at_q ); // m: the weight's lever about that drive
};
