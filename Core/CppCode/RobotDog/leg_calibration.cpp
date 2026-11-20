#include "leg_calibration.h"
#include "dog_platform.h"
#include "leg_transmission.h"
#include <cmath>
#include <algorithm>


// The legs in the order of the safe march (gait_generator.cpp): each lift is followed by the leg diagonally behind it.
static const int ORDER[LEGS_COUNT] = { 3, 1, 2, 0 }; // RR, FR, RL, FL (DogLegId)
static const int FL = 0, FR = 1, RL = 2, RR = 3;

static const double LEARN_S     = 1.0;
static const double SHIFT_S     = 1.5;  // the body onto three legs and back: as gentle as the safe march (0.9 s there)
static const double UNLOAD_S    = 0.4;  // the feed-forward of the leg about to lift goes to the other three
static const double LIFT_S      = 0.6;
static const double AIR_S       = 0.3;  // the foot holds still in the air for a moment before it goes down
static const double PLACE_S     = 0.8;
static const double STEP_MOVE_S = 0.8;
static const double STEP_DOWN_S = 0.6;
static const double LOAD_S      = 0.4;
static const double ROTATE_S    = 2.5;
static const double TRIM_S      = 2.0;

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
  }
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
    || params.turn_step_deg <= 0.0f || params.lower_speed_m_s <= 0.0f || params.fit_to_n <= params.fit_from_n )
  {
    DOG_LOG_ERR( "LegCalibration: bad parameters" );
    return false;
  }

  stance_m = stand_pos;
  for ( int i = 0; i < LEGS_COUNT; ++i )
    origin_m[i] = legs[i]->legOriginBodyMm() / MILLIMETERS_IN_METER;

  turn_steps    = std::max( 1, (int)std::ceil( std::fabs( params.turn_deg ) / params.turn_step_deg - 1e-3f ) );
  turn_step_rad = DEG2RAD( params.turn_deg / turn_steps );

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    Vector3 const p_body = origin_m[i] + stance_m;
    turn_to_m [i] = rotateZ( p_body, -turn_step_rad ) - p_body;
    turn_to_m [i].z = 0.0f;
    turn_off_m[i] = Vector3( 0.0f, 0.0f, 0.0f );
    weight    [i] = 1.0f;
  }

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

    if ( params.places > 1 )
      for ( int moved = 0; moved < 2; ++moved ) // the stepping foot before and after its move; the legs before it have stepped
      {
        Vector3 off[LEGS_COUNT];
        for ( int i = 0; i < LEGS_COUNT; ++i )
        {
          int pos = 0;
          while ( ORDER[pos] != i ) ++pos;
          off[i] = ( pos < k || ( pos == k && moved ) ) ? turn_to_m[i] : Vector3( 0.0f, 0.0f, 0.0f );
        }
        const Vector3 turn_shift = shiftFor( s, off );
        for ( int i = 0; i < LEGS_COUNT; ++i )
          t[i] = stance_m + turn_shift + off[i];
        t[s].z += params.lift_m;
        if ( !reachable( t, "turning" ) )
          return false;
      }
  }

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    trim_from_mm[i] = trim_to_mm[i] = legs[i]->lengthTrimMm();
    sign_hip[i] = sign_knee[i] = 1.0f;
    learn_n[i] = 0;
    for ( double& v : learn_sum[i] ) v = 0.0;
  }

  stage = Stage::MEASURE;
  place = round = leg_k = turn_step = 0;
  meas_rounds = check_rounds_done = 0;
  turned_deg = 0.0f;
  stop_requested = aborting = failed = false;
  swing = -1;
  shift_k = 0.0f;
  swing_dz_m = 0.0f;

  // A leg cycle: shift, unload, lift, air, lower (up to (lift + search) / speed), place, back.
  const double leg_s   = SHIFT_S + UNLOAD_S + LIFT_S + AIR_S + ( params.lift_m + 0.012 ) / params.lower_speed_m_s + PLACE_S + SHIFT_S;
  const double step_s  = SHIFT_S + UNLOAD_S + LIFT_S + STEP_MOVE_S + STEP_DOWN_S + LOAD_S + SHIFT_S;
  const double total_s = LEARN_S + LEGS_COUNT * leg_s * ( params.places * params.rounds_per_place + params.check_rounds )
                       + ( params.places - 1 ) * turn_steps * ( LEGS_COUNT * step_s + ROTATE_S ) + TRIM_S;

  DOG_LOG( "LegCalibration: %d place(s) x %d round(s), turning %0.0f deg between places (%d step(s)), then %d check round(s) - about %0.0f min",
           params.places, params.rounds_per_place, params.turn_deg, turn_steps, params.check_rounds, total_s / 60.0 );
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

void LegCalibrationController::startTurnStep( double time )
{
  for ( Vector3& o : turn_off_m )
    o = Vector3( 0.0f, 0.0f, 0.0f );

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

  if ( stage == Stage::TURN )
  {
    if ( leg_k < LEGS_COUNT )
      startLegCycle( ORDER[leg_k], time );
    else
    {
      leg_k = 0;
      setPhase( Phase::ROTATE, time );
    }
    return;
  }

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
    stage = Stage::TURN;
    turn_step = 0;
    DOG_LOG( "LegCalibration: turning %0.0f deg to place %d", params.turn_deg, place + 1 );
    startTurnStep( time );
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
      setPhase( stage == Stage::TURN ? Phase::STEP_MOVE : Phase::AIR, time );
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

  case Phase::STEP_MOVE:
    turn_off_m[swing] = turn_to_m[swing] * smooth01( t / STEP_MOVE_S );
    if ( t >= STEP_MOVE_S )
      setPhase( Phase::STEP_DOWN, time );
    break;

  case Phase::STEP_DOWN:
    swing_dz_m = params.lift_m * ( 1.0f - smooth01( t / STEP_DOWN_S ) );
    if ( t >= STEP_DOWN_S )
      setPhase( Phase::LOAD, time );
    break;

  case Phase::LOAD:
    weight[swing] = smooth01( t / LOAD_S );
    if ( t >= LOAD_S )
      setPhase( Phase::UNSHIFT, time );
    break;

  case Phase::UNSHIFT:
    shift_k = 1.0f - smooth01( t / SHIFT_S );
    if ( t >= SHIFT_S )
    {
      shift_k = 0.0f;
      endLegCycle( time );
    }
    break;

  case Phase::ROTATE:
    {
      // All four feet down: they go back to their places under the hips by a ROTATION about the body centre (not a straight line,
      // which would pull them towards each other on the way), so they stay put on the floor and the body turns.
      const Real angle = turn_step_rad * ( 1.0f - smooth01( t / ROTATE_S ) );
      for ( int i = 0; i < LEGS_COUNT; ++i )
      {
        Vector3 const p_body = origin_m[i] + stance_m;
        turn_off_m[i] = rotateZ( p_body, -angle ) - p_body;
        turn_off_m[i].z = 0.0f;
      }

      if ( t >= ROTATE_S )
      {
        for ( Vector3& o : turn_off_m )
          o = Vector3( 0.0f, 0.0f, 0.0f );
        turned_deg += RAD2DEG( turn_step_rad );

        if ( stop_requested )
        {
          finish( time, "stopped on request" );
          break;
        }

        if ( ++turn_step < turn_steps )
          startTurnStep( time );
        else
        {
          stage = Stage::MEASURE;
          DOG_LOG( "LegCalibration: place %d (turned %0.0f deg)", place + 1, turned_deg );
          leg_k = 0;
          startLegCycle( ORDER[0], time );
        }
      }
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

  return commandFeet(); // DONE included: the stance pose, exactly
}

// ------------------------------------------------------------------------------------------------- helpers

Vector3 LegCalibrationController::footTarget( int i ) const
{
  Vector3 p = stance_m + shift_m * shift_k + turn_off_m[i];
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
// through its two neighbours (the edge it would tip over towards the lifted foot). While turning, the feet that have already stepped
// skew that line (a 7.5 deg step moves a foot by up to 40 mm): there the shift is corrected along the line's normal so that the margin
// stays what it is on the nominal feet (otherwise 15 mm of sideways shift left ~7 mm instead of ~28 in the simulation).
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
