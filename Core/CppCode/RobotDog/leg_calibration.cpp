#include "leg_calibration.h"
#include "dog_platform.h"
#include "leg_transmission.h"
#include <cmath>
#include <algorithm>
#include <cstdio>


// The legs in the order of the safe march (gait_generator.cpp): each lift is followed by the leg diagonally behind it.
static const int ORDER[LEGS_COUNT] = { 3, 1, 2, 0 }; // RR, FR, RL, FL (DogLegId)
static const int FL = 0, FR = 1, RL = 2, RR = 3;

// Turning: round the body, as the feet put down once more after a gait (robot_dog.cpp, RESETTLE_ORDER) - from one foot to the next
// the body moves along one axis only (60 mm forward / back or 70 mm sideways) and never across the middle as the march order does (92 mm).
// Round the body the same way as it turns: the other way round, a clockwise turn needs ~25 mm more sideways reach (the bench, 2026-11-28:
// it ran out at turn_reach_deg 7.5 instead of 11). The clockwise order is the mirror image of the counter-clockwise one (left <-> right).
static const int TURN_ORDER_CCW[LEGS_COUNT] = { 3, 1, 0, 2 }; // RR, FR, FL, RL
static const int TURN_ORDER_CW [LEGS_COUNT] = { 2, 0, 1, 3 }; // RL, FL, FR, RR

static const double LEARN_S     = 1.0;
static const double SHIFT_S     = 1.5;  // the body onto three legs and back: as gentle as the safe march (0.9 s there)
static const double UNLOAD_S    = 0.4;  // the feed-forward of the leg about to lift goes to the other three
static const double LIFT_S      = 0.6;
static const double AIR_S       = 0.3;  // the foot holds still in the air for a moment before it goes down
static const double PLACE_S     = 0.8;
static const double TRIM_S      = 2.0;

// A turning step: the timings of the feet put down once more after a gait (robot_dog.cpp, RESETTLE_*), which the robot does well,
// and a swing as long as walk-s has for its 10 cm stride. 2.8 s a step (the old turn: 5.8 s a step and 2.5 s for every 7.5 deg).
static const double TURN_SHIFT_S  = 1.0;   // the body from one foot's shift to the next one's, all four feet down (up to 70 mm)
static const double TURN_UNLOAD_S = 0.25;
static const double TURN_LIFT_S   = 0.3;
static const double TURN_SWING_S  = 0.6;   // the foot goes to its new place, the body turns behind it (up to 2/3 of turn_reach_deg)
static const double TURN_DOWN_S   = 0.35;
static const double TURN_LOAD_S   = 0.3;
static const double TURN_STEP_S   = TURN_SHIFT_S + TURN_UNLOAD_S + TURN_LIFT_S + TURN_SWING_S + TURN_DOWN_S + TURN_LOAD_S;

static const Real   TURN_MIN_STEP_RAD = DEG2RAD( 0.25f );  // a step shorter than this, and no turn with it: not worth a lift
static const Real   TURN_EPS_RAD      = 1e-5f;

static const u32    MAX_TORQUE_AGE_MS = 60;    // the drives are asked every 24 ms (MotorLoadGuard)
static const double TORQUE_STALE_S    = 0.15;  // this long without a fresh reading while measuring: stop

static const Real   LEARN_MIN_FF_NM     = 1.0f;  // the stand pose gives ~2.9 N*m to every hip and knee
static const Real   LEARN_MIN_SHARE     = 0.4f;  // ... and a drive that carries less than this share of it is not standing on anything
static const int    FIT_MIN_SAMPLES     = 8;
static const Real   FIT_MIN_SPAN_N      = 10.0f;
static const Real   MIN_SEARCH_M        = 0.008f;  // a leg that cannot look at least this far below its stance height: not started
static const Real   SEARCH_STEP_M       = 0.001f;
static const Real   BASELINE_SKIP_M     = 0.001f;  // the zero of the foot's force: from this far down (the drives up to speed) ...
static const Real   BASELINE_DROP_M     = 0.006f;  // ... over this much more of the way down, surely in the air
static const Real   LIFT_MARGIN_M       = 0.003f;  // the floor met this close to where the zero was taken: the foot never came off it


static Real smooth01( double t )
{
  if ( t <= 0.0 ) return 0.0f;
  if ( t >= 1.0 ) return 1.0f;
  const Real x = static_cast<Real>( t );
  return x * x * ( 3.0f - 2.0f * x );
}

static Vector3 rotateZ( Vector3 const& v, Real angle_rad )
{
  const Real c = std::cos( angle_rad ), s = std::sin( angle_rad );
  return Vector3( c * v.x - s * v.y, s * v.x + c * v.y, v.z );
}

static Real signOf( Real v ) { return v >= 0.0f ? 1.0f : -1.0f; }


LegCalibrationController::LegCalibrationController(
    RobotDog_Leg& leg_fl
  , RobotDog_Leg& leg_fr
  , RobotDog_Leg& leg_rl
  , RobotDog_Leg& leg_rr
)
  : legs { &leg_fl, &leg_fr, &leg_rl, &leg_rr }
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    weight[i]        = 1.0f;
    sign_hip[i]      = 1.0f;
    sign_knee[i]     = 1.0f;
    slope_mm_per_n[i] = 0.0f;
    search_leg_m[i]  = 0.0f;
    cur_mm[i]        = 0.0f;
    trim_from_mm[i]  = 0.0f;
    trim_to_mm[i]    = 0.0f;
    foot_alpha[i]    = 0.0f;
    turn_off_m[i]    = Vector3( 0.0f, 0.0f, 0.0f );
  }
  for ( int j = 0; j < MAX_TURN_STEPS; ++j )
  {
    turn_leg[j]   = 0;
    turn_alpha[j] = turn_psi[j] = 0.0f;
  }
  body_shift_m = shift_from_m = shift_m = Vector3( 0.0f, 0.0f, 0.0f );
}

// ------------------------------------------------------------------------------------------------- start

bool LegCalibrationController::start( Vector3 const& stand_pos, double time, LegCalibrationParams const& p )
{
  phase  = Phase::IDLE;
  params = p;

  for ( RobotDog_Leg const* leg : legs )
    if ( !leg->isActive() )
    {
      DOG_LOG_ERR( "LegCalibration: needs all four legs - %s is off", leg->name() );
      return false;
    }

  if ( params.places < 1 || params.rounds_per_place < 1 || params.check_rounds < 0
    || params.places * params.rounds_per_place > MAX_ROUNDS || params.check_rounds > MAX_ROUNDS
    || params.turn_reach_deg <= 0.0f || params.step_lift_m <= 0.0f
    || params.lower_speed_m_s <= 0.0f || params.fit_to_n <= params.fit_from_n )
  {
    DOG_LOG_ERR( "LegCalibration: bad parameters" );
    return false;
  }

  stance_m = stand_pos;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    origin_m  [i] = legs[i]->legOriginBodyMm() / MILLIMETERS_IN_METER;
    turn_off_m[i] = Vector3( 0.0f, 0.0f, 0.0f );
    foot_alpha[i] = 0.0f;
    weight    [i] = 1.0f;
  }
  body_shift_m = shift_from_m = Vector3( 0.0f, 0.0f, 0.0f );
  body_psi = 0.0f;

  if ( params.places > 1 && !planTurn() )
    return false;

  // Everything the legs will be asked for, checked before anything moves.
  for ( int k = 0; k < LEGS_COUNT; ++k )
  {
    const int s = ORDER[k];
    const Vector3 shift = shiftFor( s, turn_off_m );   // all zero here: the measuring shift

    Vector3 t[LEGS_COUNT];
    for ( int i = 0; i < LEGS_COUNT; ++i )
      t[i] = stance_m + shift;
    t[s].z += params.lift_m;
    if ( !reachable( t, "measuring" ) )
      return false;

    // How far down the foot may look for the floor: as far as asked, or as far as the leg reaches there.
    Vector3 down = stance_m + shift;
    search_leg_m[s] = 0.0f;
    for ( Real d = SEARCH_STEP_M; d <= params.search_m + 1e-6f; d += SEARCH_STEP_M )
    {
      down.z = stance_m.z - d;
      if ( !canReach( s, down ) )
        break;
      search_leg_m[s] = d;
    }
    if ( search_leg_m[s] < MIN_SEARCH_M )
    {
      DOG_LOG_ERR( "LegCalibration: %s can look for the floor only %0.0f mm below its stance height (a straight leg: a positive trim?) - not started",
                   legs[s]->name(), search_leg_m[s] * MILLIMETERS_IN_METER );
      return false;
    }
  }

  if ( params.places > 1 && !checkTurn() )
    return false;

  if ( params.places > 1 )
  {
    // The plan, as foot: where it is put / the body's yaw once it is down, deg from the start of the turn.
    char buf[ 12 * MAX_TURN_STEPS + 1 ];
    int  len = 0;
    for ( int j = 0; j < turn_n && len < (int)sizeof( buf ) - 16; ++j )
    {
      static const char* const SHORT[LEGS_COUNT] = { "FL", "FR", "RL", "RR" };
      len += snprintf( buf + len, sizeof( buf ) - len, " %s %0.0f/%0.0f", SHORT[turn_leg[j]],
                       RAD2DEG( turn_alpha[j] ) * turn_dir, RAD2DEG( turn_psi[j] ) * turn_dir );
    }
    DOG_LOG( "LegCalibration: a turn, foot where to / body yaw after, deg:%s", buf );
  }

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    trim_from_mm[i] = trim_to_mm[i] = legs[i]->lengthTrimMm();
    sign_hip[i] = sign_knee[i] = 1.0f;
    learn_n[i] = 0;
    for ( double& v : learn_sum[i] ) v = 0.0;
  }

  stage = Stage::MEASURE;
  place = round = leg_k = turn_j = 0;
  meas_rounds = check_rounds_done = 0;
  turned_deg = 0.0f;
  stop_requested = aborting = failed = false;
  swing = -1;
  shift_k = 0.0f;
  swing_dz_m = 0.0f;

  // A leg cycle: shift, unload, lift, air, lower (up to (lift + search) / speed), place, back.
  // A turn: its steps, then the body back to the middle.
  const double leg_s   = SHIFT_S + UNLOAD_S + LIFT_S + AIR_S + ( params.lift_m + 0.012 ) / params.lower_speed_m_s + PLACE_S + SHIFT_S;
  const double turn_s  = params.places > 1 ? turn_n * TURN_STEP_S + TURN_SHIFT_S : 0.0;
  const double total_s = LEARN_S + LEGS_COUNT * leg_s * ( params.places * params.rounds_per_place + params.check_rounds )
                       + ( params.places - 1 ) * turn_s + TRIM_S;

  DOG_LOG( "LegCalibration: %d place(s) x %d round(s), turning %0.0f deg between places (%d foot steps, %0.0f s), then %d check round(s) - about %0.1f min",
           params.places, params.rounds_per_place, params.turn_deg, params.places > 1 ? turn_n : 0, turn_s, params.check_rounds, total_s / 60.0 );
  DOG_LOG( "LegCalibration: trims now FL %+0.1f  FR %+0.1f  RL %+0.1f  RR %+0.1f mm", trim_from_mm[FL], trim_from_mm[FR], trim_from_mm[RL], trim_from_mm[RR] );
  if ( *std::min_element( search_leg_m, search_leg_m + LEGS_COUNT ) < params.search_m - 1e-6f )
    DOG_LOG( "LegCalibration: the feet look for the floor down to FL %0.0f  FR %0.0f  RL %0.0f  RR %0.0f mm below their stance height",
             search_leg_m[FL] * MILLIMETERS_IN_METER, search_leg_m[FR] * MILLIMETERS_IN_METER, search_leg_m[RL] * MILLIMETERS_IN_METER, search_leg_m[RR] * MILLIMETERS_IN_METER );

  setPhase( Phase::LEARN, time );
  return true;
}

// ------------------------------------------------------------------------------------------------- the sequence

void LegCalibrationController::setPhase( Phase p, double time )
{
  phase = p;
  phase_start_s = time;
}

void LegCalibrationController::startLegCycle( int leg, double time )
{
  swing   = leg;
  shift_m = shiftFor( leg, turn_off_m );
  shift_k = 0.0f;
  swing_dz_m = swing_dz_from_m = 0.0f;

  air_t1_sum = air_t2_sum = 0.0;
  air_n = 0;
  fit.reset();
  max_fz_n = 0.0f;
  touched  = false;
  torque_ok_s = time;

  setPhase( Phase::SHIFT, time );
}

void LegCalibrationController::startTurn( double time )
{
  stage  = Stage::TURN;
  turn_j = 0;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    foot_alpha[i] = 0.0f;
    turn_off_m[i] = Vector3( 0.0f, 0.0f, 0.0f );
  }
  body_psi     = 0.0f;
  body_shift_m = Vector3( 0.0f, 0.0f, 0.0f ); // the measuring cycle has just brought the body back to the middle
  shift_k      = 0.0f;

  DOG_LOG( "LegCalibration: turning %0.0f deg to place %d (%d foot steps)", params.turn_deg, place + 1, turn_n );
  startTurnStep( time );
}

void LegCalibrationController::startTurnStep( double time )
{
  // All four feet down: the body goes from where it is to the shift for this foot (counted for the feet where they stand now).
  swing = turn_leg[turn_j];
  turnOffsets( foot_alpha, body_psi, turn_off_m );
  shift_from_m = body_shift_m;
  shift_m      = shiftFor( swing, turn_off_m );
  swing_dz_m   = 0.0f;
  setPhase( Phase::TURN_SHIFT, time );
}

void LegCalibrationController::endTurn( double time )
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    foot_alpha[i] = 0.0f;
    turn_off_m[i] = Vector3( 0.0f, 0.0f, 0.0f );
  }
  body_psi     = 0.0f;
  body_shift_m = shift_m = Vector3( 0.0f, 0.0f, 0.0f );
  shift_k      = 0.0f;
  swing        = -1;
  turned_deg  += params.turn_deg;
  stage        = Stage::MEASURE;

  if ( stop_requested )
  {
    finish( time, "stopped on request" );
    return;
  }

  DOG_LOG( "LegCalibration: place %d (turned %0.0f deg)", place + 1, turned_deg );
  leg_k = 0;
  startLegCycle( ORDER[0], time );
}

void LegCalibrationController::endLegCycle( double time )
{
  swing = -1;

  if ( aborting )
  {
    finish( time, "stopped" );
    return;
  }

  ++leg_k;

  if ( leg_k < LEGS_COUNT )
  {
    if ( stop_requested )
      finish( time, "stopped on request" );
    else
      startLegCycle( ORDER[leg_k], time );
    return;
  }

  // A round is complete.
  leg_k = 0;

  if ( stage == Stage::CHECK )
  {
    for ( int i = 0; i < LEGS_COUNT; ++i )
      check_mm[check_rounds_done][i] = cur_mm[i];
    ++check_rounds_done;
    logRound( "check round", check_rounds_done, cur_mm );

    if ( check_rounds_done < params.check_rounds && !stop_requested )
      startLegCycle( ORDER[0], time );
    else
      finish( time, stop_requested ? "stopped on request" : "done" );
    return;
  }

  for ( int i = 0; i < LEGS_COUNT; ++i )
    meas_mm[meas_rounds][i] = cur_mm[i];
  ++meas_rounds;
  logRound( "round", meas_rounds, cur_mm );

  if ( stop_requested )
  {
    finish( time, "stopped on request" );
    return;
  }

  if ( ++round < params.rounds_per_place )
  {
    startLegCycle( ORDER[0], time );
    return;
  }

  round = 0;

  if ( ++place < params.places )
  {
    startTurn( time );
    return;
  }

  computeTrims();
  setPhase( Phase::TRIM, time );
}

void LegCalibrationController::computeTrims()
{
  // drop[S] = common + (e_FL + e_RR) - (e_FR + e_RL) for S = FL, RR and the opposite for S = FR, RL, where e_i is how much
  // longer leg i really is: the body rests on the other three, and the plane through them puts the corner of S lower by exactly that.
  // diagonalMm() = (e_FL + e_RR) - (e_FR + e_RL); lengthening FL and RR by -d/4 each and FR and RL by +d/4 each makes it zero.
  double sum = 0.0;
  for ( int r = 0; r < meas_rounds; ++r )
    sum += diagonalMm( meas_mm[r] );

  const Real d = static_cast<Real>( sum / meas_rounds );
  const Real delta[LEGS_COUNT] = { -0.25f * d, +0.25f * d, +0.25f * d, -0.25f * d };

  bool clamped = false;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    Real t = trim_from_mm[i] + delta[i];
    if ( std::fabs( t ) > MAX_LEG_LENGTH_TRIM_MM )
    {
      t = std::max( -MAX_LEG_LENGTH_TRIM_MM, std::min( MAX_LEG_LENGTH_TRIM_MM, t ) );
      clamped = true;
    }
    trim_to_mm[i] = t;
  }

  DOG_LOG( "LegCalibration: trims FL %+0.1f  FR %+0.1f  RL %+0.1f  RR %+0.1f mm -> FL %+0.1f  FR %+0.1f  RL %+0.1f  RR %+0.1f mm",
           trim_from_mm[FL], trim_from_mm[FR], trim_from_mm[RL], trim_from_mm[RR], trim_to_mm[FL], trim_to_mm[FR], trim_to_mm[RL], trim_to_mm[RR] );

  if ( clamped )
    DOG_LOG_ERR( "LegCalibration: a trim hit its limit of %0.0f mm - a zero is far off (or a belt skipped a tooth): check the legs", MAX_LEG_LENGTH_TRIM_MM );
}

void LegCalibrationController::startCheck( double time )
{
  stage = Stage::CHECK;
  round = leg_k = 0;
  startLegCycle( ORDER[0], time );
}

void LegCalibrationController::abort( double time, char const* why )
{
  DOG_LOG_ERR( "LegCalibration: %s %s - stopping%s", swing >= 0 ? legs[swing]->name() : "-", why,
               stage == Stage::CHECK ? " (the new trims stay)" : ", the trims are not changed" );

  aborting = true;
  failed   = true;
  weight[swing] = 0.0f;
  swing_dz_from_m = swing_dz_m;
  setPhase( Phase::PLACE, time );
}

void LegCalibrationController::finish( double time, char const* why )
{
  setPhase( Phase::DONE, time );
  swing = -1;
  for ( Real& w : weight )
    w = 1.0f;

  if ( meas_rounds > 0 )
  {
    double sum_d = 0.0, sum_c = 0.0;
    Real min_d = 1e9f, max_d = -1e9f;
    for ( int r = 0; r < meas_rounds; ++r )
    {
      const Real d = diagonalMm( meas_mm[r] );
      sum_d += d;
      sum_c += commonMm( meas_mm[r] );
      min_d = std::min( min_d, d );
      max_d = std::max( max_d, d );
    }

    DOG_LOG( "LegCalibration: %d round(s), turned %0.0f deg: diagonal %+0.1f mm (from %+0.1f to %+0.1f), common sinking %+0.1f mm",
             meas_rounds, turned_deg, sum_d / meas_rounds, min_d, max_d, sum_c / meas_rounds );
    DOG_LOG( "LegCalibration:   diagonal = how much FL+RR are longer than FR+RL; common = how far a corner sinks when its foot lifts, beyond what"
             " the sag compensation expects (0 = the wind-up stiffness numbers are right, > 0 = they are too high)" );
    DOG_LOG( "LegCalibration:   the floor gave way under the pushing foot by FL %0.2f  FR %0.2f  RL %0.2f  RR %0.2f mm per 10 N (last round)",
             slope_mm_per_n[FL] * 10.0f, slope_mm_per_n[FR] * 10.0f, slope_mm_per_n[RL] * 10.0f, slope_mm_per_n[RR] * 10.0f );
  }

  if ( check_rounds_done > 0 )
  {
    double sum_d = 0.0, sum_c = 0.0;
    for ( int r = 0; r < check_rounds_done; ++r )
    {
      sum_d += diagonalMm( check_mm[r] );
      sum_c += commonMm( check_mm[r] );
    }
    DOG_LOG( "LegCalibration: with the new trims: diagonal %+0.1f mm, common sinking %+0.1f mm (%d check round(s))",
             sum_d / check_rounds_done, sum_c / check_rounds_done, check_rounds_done );
  }

  bool changed = false;
  for ( int i = 0; i < LEGS_COUNT; ++i )
    changed = changed || std::fabs( legs[i]->lengthTrimMm() - trim_from_mm[i] ) > 1e-3f;

  if ( changed )
    DOG_LOG( "LegCalibration: for robot_wiring.cpp:  LENGTH_TRIM_FL = %+0.1ff;  LENGTH_TRIM_FR = %+0.1ff;  LENGTH_TRIM_RL = %+0.1ff;  LENGTH_TRIM_RR = %+0.1ff;",
             legs[FL]->lengthTrimMm(), legs[FR]->lengthTrimMm(), legs[RL]->lengthTrimMm(), legs[RR]->lengthTrimMm() );

  DOG_LOG( "LegCalibration: %s%s", why, changed ? " - the new trims are in use until the power goes off" : " - the trims are unchanged" );
}

// ------------------------------------------------------------------------------------------------- every tick

bool LegCalibrationController::update( double time )
{
  if ( phase == Phase::IDLE || phase == Phase::DONE )
    return true;

  const double t = phaseT( time );

  switch ( phase )
  {
  case Phase::LEARN:
    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      LegActuatorTorques raw;
      if ( !legs[i]->motors().readDriveTorquesNm( raw, MAX_TORQUE_AGE_MS ) )
        continue;
      LegActuatorTorques const& ff = legs[i]->feedForwardTorquesNm();
      learn_sum[i][0] += raw.t1;
      learn_sum[i][1] += raw.t2;
      learn_sum[i][2] += ff.t1;
      learn_sum[i][3] += ff.t2;
      ++learn_n[i];
    }

    if ( t >= LEARN_S )
    {
      for ( int i = 0; i < LEGS_COUNT; ++i )
      {
        if ( learn_n[i] < 10 )
        {
          DOG_LOG_ERR( "LegCalibration: no current readings from %s - not started", legs[i]->name() );
          failed = true;
          finish( time, "not started" );
          return true;
        }

        const Real drv[2] = { Real( learn_sum[i][0] / learn_n[i] ), Real( learn_sum[i][1] / learn_n[i] ) };
        const Real ff [2] = { Real( learn_sum[i][2] / learn_n[i] ), Real( learn_sum[i][3] / learn_n[i] ) };

        for ( int j = 0; j < 2; ++j )
          if ( std::fabs( ff[j] ) < LEARN_MIN_FF_NM || std::fabs( drv[j] ) < LEARN_MIN_SHARE * std::fabs( ff[j] ) )
          {
            DOG_LOG_ERR( "LegCalibration: the %s %s carries %0.2f N*m of the %0.2f planned - is the robot standing on the floor? Not started",
                         legs[i]->name(), j == 0 ? "hip" : "knee", std::fabs( drv[j] ), std::fabs( ff[j] ) );
            failed = true;
            finish( time, "not started" );
            return true;
          }

        sign_hip [i] = signOf( drv[0] * ff[0] );
        sign_knee[i] = signOf( drv[1] * ff[1] );
      }

      DOG_LOG( "LegCalibration: carrying, N*m (hip / knee):  FL %0.1f / %0.1f  FR %0.1f / %0.1f  RL %0.1f / %0.1f  RR %0.1f / %0.1f; current signs %c%c %c%c %c%c %c%c",
               std::fabs( learn_sum[FL][0] / learn_n[FL] ), std::fabs( learn_sum[FL][1] / learn_n[FL] ),
               std::fabs( learn_sum[FR][0] / learn_n[FR] ), std::fabs( learn_sum[FR][1] / learn_n[FR] ),
               std::fabs( learn_sum[RL][0] / learn_n[RL] ), std::fabs( learn_sum[RL][1] / learn_n[RL] ),
               std::fabs( learn_sum[RR][0] / learn_n[RR] ), std::fabs( learn_sum[RR][1] / learn_n[RR] ),
               sign_hip[FL] > 0 ? '+' : '-', sign_knee[FL] > 0 ? '+' : '-', sign_hip[FR] > 0 ? '+' : '-', sign_knee[FR] > 0 ? '+' : '-',
               sign_hip[RL] > 0 ? '+' : '-', sign_knee[RL] > 0 ? '+' : '-', sign_hip[RR] > 0 ? '+' : '-', sign_knee[RR] > 0 ? '+' : '-' );
      if ( stop_requested )
      {
        finish( time, "stopped on request" );
        break;
      }

      DOG_LOG( "LegCalibration: place 1" );
      startLegCycle( ORDER[0], time );
    }
    break;

  case Phase::SHIFT:
    shift_k = smooth01( t / SHIFT_S );
    if ( t >= SHIFT_S )
      setPhase( Phase::UNLOAD, time );
    break;

  case Phase::UNLOAD:
    weight[swing] = 1.0f - smooth01( t / UNLOAD_S );
    if ( t >= UNLOAD_S )
      setPhase( Phase::LIFT, time );
    break;

  case Phase::LIFT:
    swing_dz_m = params.lift_m * smooth01( t / LIFT_S );
    if ( t >= LIFT_S )
      setPhase( Phase::AIR, time );
    break;

  case Phase::AIR:
    {
      Real t1, t2;
      if ( readSwingTorques( t1, t2 ) )
        torque_ok_s = time;
      if ( t >= AIR_S )
        setPhase( Phase::LOWER, time );
    }
    break;

  case Phase::LOWER:
    {
      swing_dz_m = std::max( -search_leg_m[swing], params.lift_m - params.lower_speed_m_s * static_cast<Real>( t ) );

      // The zero of the force: a few mm of the way down, past its start - surely in the air, and moving just as it will be when it
      // meets the floor. Taken per drive torque, not as a force: the gearbox friction is a torque that turns with the motion, and
      // as a force it would change with the pose on the way down.
      const Real down_m  = params.lift_m - swing_dz_m;
      const bool zeroing = down_m <= BASELINE_SKIP_M + BASELINE_DROP_M;

      Real t1, t2;
      if ( readSwingTorques( t1, t2 ) )
      {
        torque_ok_s = time;
        if ( zeroing )
        {
          if ( down_m >= BASELINE_SKIP_M )
          {
            air_t1_sum += t1;
            air_t2_sum += t2;
            ++air_n;
          }
          break;
        }
        if ( air_n < 3 )
        {
          abort( time, "no current readings" );
          break;
        }

        Real fz;
        if ( swingFz( t1 - static_cast<Real>( air_t1_sum / air_n ), t2 - static_cast<Real>( air_t2_sum / air_n ), fz ) )
        {
          max_fz_n = std::max( max_fz_n, fz );

          if ( !touched && fz >= params.touch_n )
          {
            touched    = true;
            touch_dz_m = swing_dz_m;
          }

          if ( fz >= params.fit_from_n && fz <= params.fit_to_n )
            fit.add( fz, swing_dz_m );
        }
      } else if ( time - torque_ok_s > TORQUE_STALE_S )
      {
        abort( time, "no fresh current readings" );
        break;
      }

      const bool bottom = swing_dz_m <= -search_leg_m[swing] + 1e-6f;
      if ( max_fz_n < params.fit_to_n && !bottom )
        break;

      if ( !touched )
      {
        abort( time, "found no floor down to its search depth" );
        break;
      }

      // The height at zero force: the line through (force, height) back to F = 0. Its slope is how far the foot had to go on for
      // every newton - the compliance of everything it pushes against: the leg, the body, the other legs, the floor.
      double a, b;
      const bool line_ok = fit.solve( a, b );
      const Real contact_m = line_ok ? static_cast<Real>( a ) : touch_dz_m;

      if ( contact_m > params.lift_m - BASELINE_SKIP_M - BASELINE_DROP_M - LIFT_MARGIN_M )
      {
        abort( time, "met the floor at the top of its lift: its corner sank by nearly all of it - check the legs" );
        break;
      }

      cur_mm[swing] = contact_m * MILLIMETERS_IN_METER;
      slope_mm_per_n[swing] = line_ok ? static_cast<Real>( -b ) * MILLIMETERS_IN_METER : 0.0f;

      if ( line_ok )
        DOG_LOG( "LegCalibration: %-11s met the floor %+5.1f mm from its stance height (%0.2f mm per 10 N)",
                 legs[swing]->name(), cur_mm[swing], slope_mm_per_n[swing] * 10.0f );
      else
        DOG_LOG( "LegCalibration: %-11s met the floor %+5.1f mm from its stance height (where it passed %0.0f N: no clean line)",
                 legs[swing]->name(), cur_mm[swing], params.touch_n );

      swing_dz_from_m = swing_dz_m;
      setPhase( Phase::PLACE, time );
    }
    break;

  case Phase::PLACE:
    {
      const Real s = smooth01( t / PLACE_S );
      swing_dz_m = swing_dz_from_m * ( 1.0f - s );
      weight[swing] = s;
      if ( t >= PLACE_S )
        setPhase( Phase::UNSHIFT, time );
    }
    break;

  case Phase::UNSHIFT:
    shift_k = 1.0f - smooth01( t / SHIFT_S );
    if ( t >= SHIFT_S )
    {
      shift_k = 0.0f;
      endLegCycle( time );
    }
    break;

  // ----- a step of the turn
  case Phase::TURN_SHIFT:
    body_shift_m = shift_from_m + ( shift_m - shift_from_m ) * smooth01( t / TURN_SHIFT_S );
    if ( t >= TURN_SHIFT_S )
    {
      body_shift_m = shift_m;
      setPhase( Phase::TURN_UNLOAD, time );
    }
    break;

  case Phase::TURN_UNLOAD:
    weight[swing] = 1.0f - smooth01( t / TURN_UNLOAD_S );
    if ( t >= TURN_UNLOAD_S )
      setPhase( Phase::TURN_LIFT, time );
    break;

  case Phase::TURN_LIFT:
    swing_dz_m = params.step_lift_m * smooth01( t / TURN_LIFT_S );
    if ( t >= TURN_LIFT_S )
    {
      psi_from         = body_psi;
      swing_alpha_from = foot_alpha[swing];
      setPhase( Phase::TURN_SWING, time );
    }
    break;

  case Phase::TURN_SWING:
    {
      // The foot goes round the body centre to its new place; the body turns behind it over the three planted feet, and its shift
      // follows the edge those three feet make (shiftFor()), so the centre of mass keeps its margin all the way.
      const Real s = t >= TURN_SWING_S ? 1.0f : smooth01( t / TURN_SWING_S );
      body_psi          = psi_from         + ( turn_psi  [turn_j] - psi_from         ) * s;
      foot_alpha[swing] = swing_alpha_from + ( turn_alpha[turn_j] - swing_alpha_from ) * s;
      turnOffsets( foot_alpha, body_psi, turn_off_m );
      body_shift_m = shift_m = shiftFor( swing, turn_off_m );
      if ( t >= TURN_SWING_S )
        setPhase( Phase::TURN_DOWN, time );
    }
    break;

  case Phase::TURN_DOWN:
    swing_dz_m = params.step_lift_m * ( 1.0f - smooth01( t / TURN_DOWN_S ) );
    if ( t >= TURN_DOWN_S )
    {
      swing_dz_m = 0.0f;
      setPhase( Phase::TURN_LOAD, time );
    }
    break;

  case Phase::TURN_LOAD:
    weight[swing] = smooth01( t / TURN_LOAD_S );
    if ( t >= TURN_LOAD_S )
    {
      weight[swing] = 1.0f;
      swing = -1;
      if ( ++turn_j < turn_n )
        startTurnStep( time );
      else
      {
        // The last foot is down: the body back to the middle, and what is left of its turn (all four feet down), then measure.
        shift_from_m = body_shift_m;
        psi_from     = body_psi;
        setPhase( Phase::TURN_CENTRE, time );
      }
    }
    break;

  case Phase::TURN_CENTRE:
    {
      const Real s = t >= TURN_SHIFT_S ? 1.0f : smooth01( t / TURN_SHIFT_S );
      body_shift_m = shift_from_m * ( 1.0f - s );
      body_psi     = psi_from + ( turn_total_rad - psi_from ) * s;
      turnOffsets( foot_alpha, body_psi, turn_off_m );
      if ( t >= TURN_SHIFT_S )
        endTurn( time );
    }
    break;

  case Phase::TRIM:
    {
      const Real s = smooth01( t / TRIM_S );
      for ( int i = 0; i < LEGS_COUNT; ++i )
        legs[i]->setLengthTrimMm( trim_from_mm[i] + ( trim_to_mm[i] - trim_from_mm[i] ) * s );

      if ( t >= TRIM_S )
      {
        if ( params.check_rounds > 0 && !stop_requested )
          startCheck( time );
        else
          finish( time, stop_requested ? "stopped on request" : "done" );
      }
    }
    break;

  default:
    break;
  }

  if ( stage != Stage::TURN )
    body_shift_m = shift_m * shift_k;

  return commandFeet(); // DONE included: the stance pose, exactly
}

// ------------------------------------------------------------------------------------------------- helpers

Vector3 LegCalibrationController::footTarget( int i ) const
{
  Vector3 p = stance_m + body_shift_m + turn_off_m[i];
  if ( i == swing )
    p.z += swing_dz_m;
  return p;
}

bool LegCalibrationController::commandFeet()
{
  phys::JointAngles q[LEGS_COUNT];

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    const Vector3 target = footTarget( i );
    if ( !legs[i]->calcJointAnglesForFootTarget( target, q[i] ) )
    {
      DOG_LOG_ERR( "LegCalibration: %s cannot reach (%0.1f, %0.1f, %0.1f) mm", legs[i]->name(), target.x * 1000.0f, target.y * 1000.0f, target.z * 1000.0f );
      return false;
    }
  }

  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( !legs[i]->setJointAnglesRad( q[i] ) )
      return false;

  return true;
}

// The body shift for lifting this leg: away from it by (shift_x, shift_y), which puts the centre of mass some margin inside the line
// through its two neighbours (the edge it would tip over towards the lifted foot). While turning, the feet ahead of and behind their
// hips skew that line (8 deg moves a foot by 50 mm): there the shift is corrected along the line's normal so that the margin
// stays what it is on the nominal feet (otherwise 15 mm of sideways shift left ~7 mm instead of ~28 in the simulation).
// The turn recomputes it every tick of a swing, as the body turns over the three planted feet.
// All of it is counted from the centre of mass (params.com_*): the feet move by that too, so the body stands centred on it.
// The margin below is worked out with the centre of mass at the body origin - the same thing, everything moves by it together.
Vector3 LegCalibrationController::shiftFor( int leg, Vector3 const off[LEGS_COUNT] ) const
{
  const Vector3 nominal( signOf( origin_m[leg].x ) * params.shift_x_m, signOf( origin_m[leg].y ) * params.shift_y_m, 0.0f );

  int a = -1, b = -1, partner = -1;
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( i == leg )
      continue;
    if ( signOf( origin_m[i].x ) != signOf( origin_m[leg].x ) && signOf( origin_m[i].y ) != signOf( origin_m[leg].y ) )
      partner = i;
    else if ( a < 0 )
      a = i;
    else
      b = i;
  }

  // How far the centre of mass (the body origin) is inside the edge a-b, and the edge's inward normal, for these foot offsets.
  auto margin = [&]( Vector3 const* o, Vector3& out_n ) -> Real
  {
    auto foot = [&]( int i ) { Vector3 p = origin_m[i] + stance_m + nominal; if ( o ) p = p + o[i]; p.z = 0.0f; return p; };
    const Vector3 pa = foot( a ), pb = foot( b );
    out_n = Vector3( -( pb.y - pa.y ), pb.x - pa.x, 0.0f );
    out_n.normalize();
    if ( out_n * ( foot( partner ) - pa ) < 0.0f )
      out_n = out_n * -1.0f;
    return out_n * ( Vector3( 0.0f, 0.0f, 0.0f ) - pa );
  };

  Vector3 n0, n;
  const Real wanted = margin( nullptr, n0 );
  const Real now    = margin( off, n );
  const Vector3 com( params.com_x_m, params.com_y_m, 0.0f );
  return nominal + n * ( now - wanted ) + com;   // moving every foot by -n moves the centre of mass by +n relative to them
}

// ------------------------------------------------------------------------------------------------- the turn

// Every foot's offset from its place under the hip for the feet standing at alpha[] and the body turned by psi: a foot alpha - psi
// ahead stands where its place under the hip would be with the body turned that much further - round the body centre, as the old turn
// put its stepped feet (rotateZ( p, -angle ): with + = counter-clockwise from above, see LegCalibrationParams::turn_deg).
void LegCalibrationController::turnOffsets( Real const alpha[LEGS_COUNT], Real psi, Vector3 out[LEGS_COUNT] ) const
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    Vector3 const p_body = origin_m[i] + stance_m;
    out[i] = rotateZ( p_body, -turn_dir * ( alpha[i] - psi ) ) - p_body;
    out[i].z = 0.0f;
  }
}

// Plans one turn: the feet step round the body (TURN_ORDER_*), and with every step the body turns as far as the feet that stay down let it.
//   - a planted foot may fall behind its hip by at most the reach: the body turns no further than the hindmost of the other three + reach;
//   - and by at most 2/3 of the reach a step: the steady pace, where a foot put down a reach ahead is a reach behind three steps later,
//     just when it lifts again. Without it the first steps turn in jumps (8, 0, 0, 16 deg) while the feet behind catch up;
//   - the stepping foot goes a reach ahead of the body (never past the end of the turn).
// 30 deg with a reach of 8: 9 steps (13, 16, 16, 21, 13, 14, 14, 9, 3 deg for the feet); what the body has left to turn after the last
// one (with four feet down, as the old turn did all of it) is done while it goes back to the middle.
bool LegCalibrationController::planTurn()
{
  turn_total_rad = DEG2RAD( std::fabs( params.turn_deg ) );
  turn_dir       = params.turn_deg >= 0.0f ? 1.0f : -1.0f;
  turn_n         = 0;

  const Real reach = DEG2RAD( params.turn_reach_deg );
  const Real pace  = reach * ( 2.0f / 3.0f );

  Real a[LEGS_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f };
  Real psi  = 0.0f;
  int  idle = 0;

  for ( int j = 0; ; ++j )
  {
    bool all_there = true;
    for ( Real v : a )
      all_there = all_there && v >= turn_total_rad - TURN_EPS_RAD;
    if ( all_there )
      return true;

    if ( turn_n >= MAX_TURN_STEPS || idle >= LEGS_COUNT )
    {
      DOG_LOG_ERR( "LegCalibration: a turn of %0.0f deg does not fit %d steps with turn_reach_deg %0.1f - not started",
                   params.turn_deg, MAX_TURN_STEPS, params.turn_reach_deg );
      return false;
    }

    const int k = ( turn_dir > 0.0f ? TURN_ORDER_CCW : TURN_ORDER_CW )[j % LEGS_COUNT];

    Real hindmost = turn_total_rad;
    for ( int i = 0; i < LEGS_COUNT; ++i )
      if ( i != k )
        hindmost = std::min( hindmost, a[i] );

    const Real psi_next = std::max( psi, std::min( std::min( turn_total_rad, hindmost + reach ), psi + pace ) );
    const Real a_next   = std::min( turn_total_rad, psi_next + reach );

    if ( a_next - a[k] < TURN_MIN_STEP_RAD && psi_next - psi < TURN_MIN_STEP_RAD )
    {
      ++idle; // this foot is as far ahead as it may go already (or there): the next one
      continue;
    }

    idle = 0;
    turn_leg  [turn_n] = k;
    turn_alpha[turn_n] = a_next;
    turn_psi  [turn_n] = psi_next;
    ++turn_n;

    a[k] = a_next;
    psi  = psi_next;
  }
}

// Walks the planned turn as update() will and asks the legs for every pose on the way: the moves between two shifts (all feet down),
// the lifted foot, its swing with the body turning, the foot down, and the way back to the middle.
bool LegCalibrationController::checkTurn() const
{
  static const int SWING_SAMPLES = 8;

  Real    a[LEGS_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f };
  Real    psi = 0.0f;
  Vector3 shift( 0.0f, 0.0f, 0.0f ), off[LEGS_COUNT], t[LEGS_COUNT];

  auto check = [&]( int lifted ) -> bool
  {
    for ( int i = 0; i < LEGS_COUNT; ++i )
    {
      t[i] = stance_m + shift + off[i];
      if ( i == lifted )
        t[i].z += params.step_lift_m;
    }
    return reachable( t, "turning" );
  };

  for ( int j = 0; j < turn_n; ++j )
  {
    const int k = turn_leg[j];

    turnOffsets( a, psi, off );
    const Vector3 from = shift, to = shiftFor( k, off );
    for ( int s = 1; s <= 2; ++s )
    {
      shift = from + ( to - from ) * ( 0.5f * s );
      if ( !check( -1 ) )
        return false;
    }
    if ( !check( k ) )
      return false;

    Real aa[LEGS_COUNT] = { a[0], a[1], a[2], a[3] };
    for ( int s = 1; s <= SWING_SAMPLES; ++s )
    {
      const Real f = Real( s ) / SWING_SAMPLES;
      aa[k] = a[k] + ( turn_alpha[j] - a[k] ) * f;
      turnOffsets( aa, psi + ( turn_psi[j] - psi ) * f, off );
      shift = shiftFor( k, off );
      if ( !check( k ) )
        return false;
    }
    if ( !check( -1 ) )
      return false;

    a[k] = turn_alpha[j];
    psi  = turn_psi[j];
  }

  const Vector3 from = shift;
  for ( int s = 1; s <= 2; ++s )
  {
    shift = from * ( 1.0f - 0.5f * s );
    turnOffsets( a, psi + ( turn_total_rad - psi ) * ( 0.5f * s ), off );
    if ( !check( -1 ) )
      return false;
  }
  return true;
}

bool LegCalibrationController::canReach( int i, Vector3 const& target ) const
{
  phys::JointAngles seed = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 ), q;
  legs[i]->motors().lastCommandedJointAnglesRad( seed );
  return legs[i]->kinematics().inverse( target, seed, q );
}

bool LegCalibrationController::reachable( Vector3 const target[LEGS_COUNT], char const* what ) const
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( !canReach( i, target[i] ) )
    {
      DOG_LOG_ERR( "LegCalibration: %s cannot reach (%0.1f, %0.1f, %0.1f) mm while %s - not started",
                   legs[i]->name(), target[i].x * 1000.0f, target[i].y * 1000.0f, target[i].z * 1000.0f, what );
      return false;
    }
  return true;
}

// The swing leg's hip and knee torques, N*m, signed as the gravity feed-forward (the signs found in LEARN).
bool LegCalibrationController::readSwingTorques( Real& out_t1, Real& out_t2 ) const
{
  LegActuatorTorques raw;
  if ( !legs[swing]->motors().readDriveTorquesNm( raw, MAX_TORQUE_AGE_MS ) )
    return false;

  out_t1 = sign_hip [swing] * raw.t1;
  out_t2 = sign_knee[swing] * raw.t2;
  return true;
}

// The vertical force on the swing foot from its hip and knee torques: the two equations of tau = -J^T F in the leg's plane,
// with the same map the gravity feed-forward uses (LegKinematics::footForceToJointTorques()), at the commanded pose.
bool LegCalibrationController::swingFz( Real t1, Real t2, Real& out_fz_n ) const
{
  RobotDog_Leg const* leg = legs[swing];

  phys::JointAngles q;
  if ( !leg->motors().lastCommandedJointAnglesRad( q ) )
    return false;

  Real tx[3], tz[3];
  leg->kinematics().footForceToJointTorques( q, Vector3( 1.0f, 0.0f, 0.0f ), tx );
  leg->kinematics().footForceToJointTorques( q, Vector3( 0.0f, 0.0f, 1.0f ), tz );
  const LegActuatorTorques ax = LegTransmission::jointToActuatorTorques( tx[0], tx[1], tx[2] );
  const LegActuatorTorques az = LegTransmission::jointToActuatorTorques( tz[0], tz[1], tz[2] );

  const Real det = ax.t1 * az.t2 - az.t1 * ax.t2;
  if ( std::fabs( det ) < 1e-6f )
    return false;

  out_fz_n = ( ax.t1 * t2 - ax.t2 * t1 ) / det;
  return std::isfinite( out_fz_n );
}

void LegCalibrationController::LineFit::reset()
{
  n = sx = sy = sxx = sxy = 0.0;
  min_x = 1e9f;
  max_x = -1e9f;
}

void LegCalibrationController::LineFit::add( Real x, Real y )
{
  n   += 1.0;
  sx  += x;
  sy  += y;
  sxx += double( x ) * x;
  sxy += double( x ) * y;
  min_x = std::min( min_x, x );
  max_x = std::max( max_x, x );
}

bool LegCalibrationController::LineFit::solve( double& a, double& b ) const
{
  const double den = n * sxx - sx * sx;
  if ( n < FIT_MIN_SAMPLES || den <= 1e-9 || max_x - min_x < FIT_MIN_SPAN_N )
    return false;
  b = ( n * sxy - sx * sy ) / den;
  a = ( sy - b * sx ) / n;
  return b < 0.0;
}

Real LegCalibrationController::diagonalMm( Real const mm[LEGS_COUNT] )
{
  return 0.25f * ( mm[FL] + mm[RR] - mm[FR] - mm[RL] );
}

Real LegCalibrationController::commonMm( Real const mm[LEGS_COUNT] )
{
  return 0.25f * ( mm[FL] + mm[FR] + mm[RL] + mm[RR] );
}

void LegCalibrationController::logRound( char const* what, int n, Real const mm[LEGS_COUNT] ) const
{
  DOG_LOG( "LegCalibration: %s %d: floor met at FL %+5.1f  FR %+5.1f  RL %+5.1f  RR %+5.1f mm -> diagonal %+0.1f, common %+0.1f mm",
           what, n, mm[FL], mm[FR], mm[RL], mm[RR], diagonalMm( mm ), commonMm( mm ) );
}
