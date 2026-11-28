#pragma once

#include "legs_group.h"
#include <zygo/math/vector/vec3.h>

using namespace zygo;


// Finds how much longer or shorter the legs really are than the kinematics believes - on the floor, by lifting the feet.
//
// Why: in the stand pose a degree of a hip or a knee zero is ~0.9 mm of leg length. Four legs zeroed with a plumb line differ by
// millimetres, a straight-leg test cannot show it (there the zeros hardly change the length), and the gaits pay for it: lifting one foot,
// the body rocks onto the diagonal of the "long" legs, and the corners of the other diagonal sink by up to 15 mm (the march, 2026-11-17).
//
// How: the same move as a step of the safe march, only slow and measured. For every leg in turn the body shifts onto the other three,
// the foot is lifted by 30 mm and then lowered at 10 mm/s until the floor takes it; the hip and knee currents tell when. Their zero is
// taken per drive on the way down, still in the air and moving, so the gearbox friction drops out. The height where it met the floor
// (a straight line through force against height, back to zero force) says how far that corner sank. Lifting the foot
// also frees it from any sideways pull the floor held it with, so a robot put down crooked measures the same as one put down straight.
// From the four heights only one thing about the legs follows: how much the diagonal FL+RR is longer than FR+RL (the rest only tilts
// or raises the body). That is split into the four length trims (RobotDog_Leg::setLengthTrimMm()), +-a quarter each.
//
// The floor itself is never flat: between the places the robot turns about its vertical axis, so every place puts the feet on other
// boards and the floor averages out. Then the trims are applied (smoothly, over 2 s) and a few check rounds show what is left.
// Everything goes to the log, ending with the line to copy into robot_wiring.cpp; the trims also stay in use until the power goes off.
//
// The turn (2026-11-28, was: every foot steps once with the body held still, then the body turns over the four planted feet,
// 7.5 deg at a time - 103 s for 30 deg): the body turns while a foot is in the air, behind it. Turning about its centre (where the
// centre of mass is, within about a centimetre) moves the centre of mass nowhere, so it costs no balance - the body shift away from the
// lifted foot keeps the margin, as in the measuring. What it buys is reach: the feet are no longer all at the far end of the step
// together. A stepping foot goes from up to turn_reach_deg behind its hip to up to turn_reach_deg ahead of it, and the other three
// fall behind by the body's turn until it is their turn. The steps are planned in start() (planTurn()) and every pose of them is
// checked there; between two feet the body goes straight from one shift to the next, not back through the middle.
//
// The drive currents give torques with a sign of each drive's own (see LegActuatorsGim::readDriveTorquesNm()): the first second, all
// feet down, finds every sign against the gravity feed-forward. It also refuses a robot that does not carry its weight (in the air).
struct LegCalibrationParams
{
  // ~3.5 min with these (2026-11-28, the new turn; ~6 min before it, and 11.4 min with 4 places x 2 rounds + 2 check rounds before
  // 2026-11-20): a second round at the same place puts the feet on the same spots of the floor again, so it adds little.
  // A turn is cheap now (30 deg in 26 s, 60 deg in 43 s): more places or bigger turns spread the feet over more of the floor.
  int  places           = 3;      // the robot turns between them (2 x 30 deg)
  int  rounds_per_place = 1;      // every leg lifted once per round
  int  check_rounds     = 1;      // with the new trims applied, at the last place
  Real turn_deg         = 30.0f;  // between two places (+ = counter-clockwise from above, - = clockwise)
  Real turn_reach_deg   = 8.0f;   // while turning, how far a foot may get from its place under the hip, as an angle about the body
                                  // centre, ahead or behind (8 deg = 50 mm). The body turns up to 2/3 of it per step (planTurn()).
                                  // With the body shift for a lift on top, a foot gets up to 95 mm from its place (the old turn: 102);
                                  // the host bench (2026-11-28) still reached at 11, and with trims up to +4 mm at 8, as the old turn
  Real step_lift_m      = 0.025f; // a turning step only has to clear the floor (a corner sinks by up to ~10 mm when its foot lifts)

  Real shift_x_m        = SAFE_SWAY_LONGITUDINAL_M; // the body moves away from the lifted foot, as in the safe gaits
  Real shift_y_m        = SAFE_SWAY_LATERAL_M;
  Real com_x_m          = 0.0f;   // ... counted from the centre of mass, body frame (RobotDogConfig::com_x_mm / com_y_mm):
  Real com_y_m          = 0.0f;   //     x = -0.020: the body goes 20 mm further forward for a rear foot, 20 mm less back for a front one
  Real lift_m           = 0.030f; // a corner may sink by up to 21 mm of this (the march of 2026-11-17: 15 mm) and still be measured
  Real search_m         = 0.015f; // how far BELOW its stance height a foot may go looking for the floor (less where the leg cannot)
  Real lower_speed_m_s  = 0.010f;

  Real fit_from_n       = 6.0f;   // the floor height: a straight line through (force, height) between these two forces
  Real fit_to_n         = 40.0f;  // ... where the lowering stops
  Real touch_n          = 15.0f;  // at least this much, or it was not the floor
};


class LegCalibrationController
{
public:
  static const int MAX_ROUNDS     = 16;
  static const int MAX_TURN_STEPS = 32;

private:
  enum class Phase : u8
  {
    IDLE, LEARN,
    SHIFT, UNLOAD, LIFT, AIR, LOWER, PLACE, UNSHIFT,                                       // measuring one leg
    TURN_SHIFT, TURN_UNLOAD, TURN_LIFT, TURN_SWING, TURN_DOWN, TURN_LOAD, TURN_CENTRE,     // one step of a turn, and its end
    TRIM, DONE
  };

  // A straight line height = a + b * force, by least squares.
  struct LineFit
  {
    double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
    Real   min_x = 0.0f, max_x = 0.0f;
    void reset();
    void add( Real x, Real y );
    bool solve( double& a, double& b ) const;   // false = too few points, too narrow a force range, or not falling
  };
  enum class Stage : u8 { MEASURE, TURN, CHECK };

  LegsArray legs;
  LegCalibrationParams params;

  Vector3 stance_m;                    // leg-local stance point of every foot (the stand pose)
  Vector3 origin_m[LEGS_COUNT];        // leg origins in the body frame
  Real    search_leg_m[LEGS_COUNT];    // params.search_m, or less where the leg cannot reach that far (a straighter leg, a positive trim)

  Phase  phase = Phase::IDLE;
  double phase_start_s = 0.0;
  Stage  stage = Stage::MEASURE;
  int    place = 0, round = 0, leg_k = 0;
  bool   stop_requested = false;
  bool   aborting = false;            // something went wrong: the foot is put down, the body centred, and the calibration ends
  bool   failed   = false;

  // The current move.
  int     swing = -1;                  // the leg in the air (or going there), -1 = none
  Vector3 shift_m;                     // the body shift of this leg cycle (turning: of this step), as an offset of every foot target
  Real    shift_k = 0.0f;              // 0..1 how much of it is applied (measuring)
  Vector3 body_shift_m;                // what every foot target is moved by now: measuring shift_m * shift_k, turning its own
  Vector3 shift_from_m;                // turning: where the current move between two shifts started
  Real    swing_dz_m = 0.0f;           // the swing foot's height above its stance point
  Real    swing_dz_from_m = 0.0f;      // ... where the current phase started it
  Real    weight[LEGS_COUNT];          // gravity feed-forward share, 0..1
  Vector3 turn_off_m[LEGS_COUNT];      // horizontal offset of every foot from its place under the hip, from the turn

  // The turn between two places, planned in start() (planTurn()): which foot steps, where to, and the body's yaw once it is down.
  // Angles about the body centre, rad, counted from where the turn started, all >= 0 (the direction is turn_dir).
  int     turn_n = 0;
  int     turn_leg  [MAX_TURN_STEPS];
  Real    turn_alpha[MAX_TURN_STEPS];  // where the foot is put
  Real    turn_psi  [MAX_TURN_STEPS];  // the body's yaw after the step
  Real    turn_total_rad = 0.0f;
  Real    turn_dir = 1.0f;
  int     turn_j = 0;                  // the step in progress
  Real    foot_alpha[LEGS_COUNT];      // where every foot stands now
  Real    body_psi = 0.0f;             // the body's yaw now
  Real    psi_from = 0.0f;             // ... where the current move started
  Real    swing_alpha_from = 0.0f;     // where the stepping foot lifted

  // Sign of each hip / knee drive's torque reading (see readDriveTorquesNm()), found in LEARN.
  Real   sign_hip [LEGS_COUNT];
  Real   sign_knee[LEGS_COUNT];
  double learn_sum[LEGS_COUNT][4];     // drive hip, drive knee, ff hip, ff knee
  int    learn_n  [LEGS_COUNT];

  // The swing foot's force (vertical, N): its hip and knee torques less their zero, taken in the air on the way down.
  double air_t1_sum = 0.0, air_t2_sum = 0.0;
  int    air_n      = 0;
  double torque_ok_s = 0.0;            // last time the torque readings were fresh
  LineFit fit;                         // height against force, going down onto the floor
  Real   max_fz_n = 0.0f;
  Real   touch_dz_m = 0.0f;            // where the force first passed touch_n (the fallback if the line is poor)
  bool   touched = false;

  // Results: the height (mm, + = above the stance point = that corner sank) where every foot met the floor, per round.
  Real   meas_mm[MAX_ROUNDS][LEGS_COUNT];
  Real   slope_mm_per_n[LEGS_COUNT];   // the last round's: how much further the foot went per newton (all the compliance it pushed against)
  int    meas_rounds = 0;
  Real   check_mm[MAX_ROUNDS][LEGS_COUNT];
  int    check_rounds_done = 0;
  Real   cur_mm[LEGS_COUNT];           // the round in progress

  Real   trim_from_mm[LEGS_COUNT];
  Real   trim_to_mm  [LEGS_COUNT];
  Real   turned_deg = 0.0f;

public:
  LegCalibrationController(
      RobotDog_Leg& leg_fl
    , RobotDog_Leg& leg_fr
    , RobotDog_Leg& leg_rl
    , RobotDog_Leg& leg_rr
  );

  // From the stand pose (stand_pos: the same local foot point for every leg, m), all feet down and carrying the robot.
  // False = refused (not all legs active, a step the legs cannot make); it has said why.
  bool start( Vector3 const& stand_pos, double time, LegCalibrationParams const& p = LegCalibrationParams() );

  // Finishes what it is doing - a foot in the air is put down, a started turn is completed - and ends with every foot at the stand pose.
  void requestStop() { stop_requested = true; }

  // false = could not command the legs: the caller stops the robot.
  bool update( double time );

  bool isRunning () const { return phase != Phase::IDLE && phase != Phase::DONE; }
  bool isFinished() const { return phase == Phase::DONE; }   // every foot at the stand pose, the trims (if any) applied
  bool hasFailed () const { return failed; }
  bool isTurning () const { return isRunning() && stage == Stage::TURN; }   // between two places

  // How much of the weight leg i may carry now, 0..1 (RobotDog::legSupportWeight()).
  Real supportWeight( int i ) const { return weight[i]; }

private:
  void   setPhase( Phase p, double time );
  double phaseT( double time ) const { return time - phase_start_s; }

  void startLegCycle( int leg, double time );
  void endLegCycle( double time );             // after UNSHIFT: the next leg, round, place, turn - or the end
  bool planTurn();                             // turn_* from params.turn_deg / turn_reach_deg; false = it does not fit MAX_TURN_STEPS
  bool checkTurn() const;                      // every pose of the planned turn reachable (start())
  void turnOffsets( Real const alpha[LEGS_COUNT], Real psi, Vector3 out[LEGS_COUNT] ) const;
  void startTurn( double time );
  void startTurnStep( double time );           // turn_leg[turn_j]
  void endTurn( double time );                 // after TURN_CENTRE: the next place's measuring, or the end
  void computeTrims();
  void startCheck( double time );
  void finish( double time, char const* why );
  void abort( double time, char const* why );  // put down, centre, end - not a fault

  bool readSwingTorques( Real& out_t1, Real& out_t2 ) const;   // false = no fresh reading
  bool swingFz( Real t1, Real t2, Real& out_fz_n ) const;
  bool commandFeet();
  bool reachable( Vector3 const target[LEGS_COUNT], char const* what ) const;
  Vector3 shiftFor( int leg, Vector3 const off[LEGS_COUNT] ) const;
  bool canReach( int i, Vector3 const& target ) const;
  Vector3 footTarget( int i ) const;

  void logRound( char const* what, int n, Real const mm[LEGS_COUNT] ) const;
  static Real diagonalMm( Real const mm[LEGS_COUNT] );
  static Real commonMm  ( Real const mm[LEGS_COUNT] );
};
