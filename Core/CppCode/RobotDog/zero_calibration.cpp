#include "zero_calibration.h"
#include "dog_platform.h"
#include <zygo/math/common/consts.h>
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <initializer_list>


static const Real   GRAVITY_M_S2   = 9.81f;
static const u32    MAX_IQ_AGE_MS  = 60;     // on the robot every drive's Iq is asked for every 24 ms (MotorLoadGuard)
static const double FADE_TIMEOUT_S = 4.0;    // the feed-forward fades out in RobotDogConfig::gravity_ff_ramp_s (1 s)
static const int    MIN_SAMPLES    = 50;     // new readings per drive and pass, at the least

static char const* const LEG_SHORT  [LEGS_COUNT] = { "FL", "FR", "RL", "RR" };
static char const* const LEG_WIRING [LEGS_COUNT] = { "leg_fl", "leg_fr", "leg_rl", "leg_rr" };
static char const* const JOINT_SHORT[3]          = { "Abd", "Hip", "Knee" };
static char const* const GROUP_NAMES[2]          = { "abductions", "hips+knees" };


// ------------------------------------------------------------------------------------------------- SineFit

void ZeroCalibrationController::SineFit::add( double angle_rad, double dir, Real y )
{
  const double v[3] = { std::sin( angle_rad ), std::cos( angle_rad ), dir };

  for ( int r = 0; r < 3; ++r )
  {
    for ( int c = 0; c < 3; ++c )
      m[r][c] += v[r] * v[c];
    b[r] += v[r] * y;
  }
  yy += (double)y * y;

  n += 1.0;
  if ( n == 1.0 || y != last_y )
    n_new += 1.0;   // the same Iq read again (it comes every ~24 ms, the loop runs every 2 ms) is not a new measurement
  last_y = y;
}

// 3x3 inverse by the adjugate; false if singular.
static bool invert3( double const a[3][3], double out[3][3] )
{
  const double c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
  const double c01 = a[1][2] * a[2][0] - a[1][0] * a[2][2];
  const double c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
  const double det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;

  if ( !std::isfinite( det ) || std::fabs( det ) < 1e-30 )
    return false;

  const double k = 1.0 / det;
  out[0][0] = c00 * k;
  out[0][1] = ( a[0][2] * a[2][1] - a[0][1] * a[2][2] ) * k;
  out[0][2] = ( a[0][1] * a[1][2] - a[0][2] * a[1][1] ) * k;
  out[1][0] = c01 * k;
  out[1][1] = ( a[0][0] * a[2][2] - a[0][2] * a[2][0] ) * k;
  out[1][2] = ( a[0][2] * a[1][0] - a[0][0] * a[1][2] ) * k;
  out[2][0] = c02 * k;
  out[2][1] = ( a[0][1] * a[2][0] - a[0][0] * a[2][1] ) * k;
  out[2][2] = ( a[0][0] * a[1][1] - a[0][1] * a[1][0] ) * k;
  return true;
}

bool ZeroCalibrationController::SineFit::solve( double out_pq[2], double out_cov[2][2] ) const
{
  if ( n_new < MIN_SAMPLES || n < 4 )
    return false;

  double inv[3][3];
  if ( !invert3( m, inv ) )
    return false;

  double beta[3];
  for ( int r = 0; r < 3; ++r )
    beta[r] = inv[r][0] * b[0] + inv[r][1] * b[1] + inv[r][2] * b[2];

  // Residual variance per sample, then widened: n samples hold only n_new independent readings.
  const double rss   = std::max( 0.0, yy - ( beta[0] * b[0] + beta[1] * b[1] + beta[2] * b[2] ) );
  const double sigma2 = rss / std::max( 1.0, n - 3.0 );
  const double widen  = n / std::max( 1.0, n_new );

  out_pq[0] = beta[0];
  out_pq[1] = beta[1];
  for ( int r = 0; r < 2; ++r )
    for ( int c = 0; c < 2; ++c )
      out_cov[r][c] = sigma2 * inv[r][c] * widen;

  return std::isfinite( beta[0] ) && std::isfinite( beta[1] );
}


// ------------------------------------------------------------------------------------------------- set-up

ZeroCalibrationController::ZeroCalibrationController(
    RobotDog_Leg& leg_fl
  , RobotDog_Leg& leg_fr
  , RobotDog_Leg& leg_rl
  , RobotDog_Leg& leg_rr
)
  : legs { &leg_fl, &leg_fr, &leg_rl, &leg_rr }
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
    follow_bad_since_s[i] = -1.0;
}

bool ZeroCalibrationController::start( Vector3 const& stand_pos, double time, ZeroCalibrationParams const& p )
{
  phase = Phase::IDLE;
  setStatus( "" );

  if ( activeLegsCount( legs ) == 0 )
  {
    DOG_LOG_ERR( "ZeroCal: there are no active legs" );
    return false;
  }

  if ( !( p.sweep_deg > 0.5f ) || !( p.speed_deg_s > 0.05f ) || !( p.move_speed_deg_s > 0.5f ) || !( p.weight_kg > 0.0f )
    || !( p.edge_deg >= 0.0f ) || !( 2.0f * p.edge_deg < p.sweep_deg ) || !( p.knee_bend_deg >= 0.0f )
    || !( p.knee_bend_deg <= 0.5f * p.sweep_deg )
    || !( p.seen_scale[0] > 0.1f ) || !( p.seen_scale[1] > 0.1f ) || !( p.seen_scale[2] > 0.1f ) )
  {
    DOG_LOG_ERR( "ZeroCal: bad parameters - not started (sweep %0.1f, speed %0.2f, edge %0.1f deg)", p.sweep_deg, p.speed_deg_s, p.edge_deg );
    return false;
  }

  params = p;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    // Where it ends. Pure math, seeded with what the leg is commanded to now - which is this very pose.
    phys::JointAngles seed = phys::JointAngles::fromDeg( 0.0, 0.0, 0.0 );
    leg->motors().lastCommandedJointAnglesRad( seed );

    if ( !leg->kinematics().inverse( stand_pos, seed, stand_q[i] ) )
    {
      DOG_LOG_ERR( "ZeroCal: %s has no stand pose - not started (target %0.1f, %0.1f, %0.1f mm)", leg->name(),
                   stand_pos.x * 1000.0f, stand_pos.y * 1000.0f, stand_pos.z * 1000.0f );
      return false;
    }
  }

  if ( !checkPoses() )
    return false;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    follow_bad_since_s[i] = -1.0;
    for ( int j = 0; j < JOINTS; ++j )
    {
      fit[i][j][0].reset();
      fit[i][j][1].reset();
      results[i][j] = Result();
    }
  }

  pass  = 0;
  group = 0;
  stop_requested = false;
  aborted        = false;
  shown_percent  = -1;

  setPhase( Phase::FADE, time );
  setStatus( "Zero 1/2: preparing" );

  const Real one_way = sweepTime();
  DOG_LOG( "ZeroCal: started - the robot on its stand, the body level, the feet in the air. The legs straight, every drive %0.0f deg "
           "either way at %0.1f deg/s, first WITHOUT the weights, then with %0.1f kg on every foot (it will ask). About %0.0f s per pass",
           params.sweep_deg, params.speed_deg_s, params.weight_kg, GROUPS * ( 2.0f * one_way + 2.0f * params.dwell_s + 2.0f ) );
  return true;
}

// The pose of group g with its drive(s) at s_deg; the knee bent by knee_bend_deg (relative, q2) all the time - 0: the leg straight.
// bend = +1 / -1: which way the knee bends, as in the stand pose (q2 > 0 there: bent backward).
//   abductions:        q = ( s, -b/2, b )      the leg straight down (or a little bent), swinging sideways
//   hips and knees:    q = ( 0, s - b/2, b )   the whole leg swinging fore and aft about the hip: a1 = s - b/2, a2 = s + b/2
static phys::JointAngles legPose( int g, Real s_deg, Real sweep_deg, Real knee_bend_deg, Real bend )
{
  (void)sweep_deg;
  const Real b = knee_bend_deg * bend;
  return g == 0 ? phys::JointAngles::fromDeg( s_deg, -0.5f * b, b )
                : phys::JointAngles::fromDeg( 0.0f, s_deg - 0.5f * b, b );
}

// The group that sweeps a drive.
static int groupOf( int joint )
{
  return joint == 0 ? 0 : 1;
}

static Real bendOf( phys::JointAngles const& stand )
{
  return stand.q2 >= 0.0f ? 1.0f : -1.0f;
}

static Real actuatorDeg( phys::JointAngles const& q, int joint )
{
  return RAD2DEG( joint == 0 ? q.q0 : joint == 1 ? q.q1 : q.q1 + q.q2 );
}

bool ZeroCalibrationController::checkPoses() const
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg const* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    const Real bend = bendOf( stand_q[i] );
    for ( int g = 0; g < GROUPS; ++g )
      for ( Real s : { -params.sweep_deg, Real( 0 ), params.sweep_deg } )
      {
        const phys::JointAngles q = legPose( g, s, params.sweep_deg, params.knee_bend_deg, bend );
        if ( !leg->kinematics().isInsideLimits( q ) )
        {
          DOG_LOG_ERR( "ZeroCal: %s cannot sweep its %s - not started (q = %0.1f, %0.1f, %0.1f deg outside its limits)",
                       leg->name(), GROUP_NAMES[g], RAD2DEG( q.q0 ), RAD2DEG( q.q1 ), RAD2DEG( q.q2 ) );
          return false;
        }
      }
  }
  return true;
}

// ------------------------------------------------------------------------------------------------- the run

Real ZeroCalibrationController::sweepTime() const
{
  return 2.0f * params.sweep_deg / params.speed_deg_s;
}

Real ZeroCalibrationController::commandedSweepDeg( double time ) const
{
  const Real t = (Real)std::min( (double)sweepTime(), std::max( 0.0, phaseT( time ) ) );
  const Real s = -params.sweep_deg + params.speed_deg_s * t;
  return phase == Phase::DOWN ? -s : s;
}

void ZeroCalibrationController::setPhase( Phase p, double time )
{
  phase = p;
  phase_start_s = time;
}

bool ZeroCalibrationController::beginMove( phys::JointAngles const targets[LEGS_COUNT], double time )
{
  return ramp.begin( legs, targets, params.move_speed_deg_s, time );
}

bool ZeroCalibrationController::commandSweep( Real s_deg )
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    if ( !leg->setJointAnglesRad( legPose( group, s_deg, params.sweep_deg, params.knee_bend_deg, bendOf( stand_q[i] ) ) ) )
      return false;
  }
  return true;
}

void ZeroCalibrationController::collect( Real s_deg, double dir, double time )
{
  const bool use = std::fabs( s_deg ) <= params.sweep_deg - params.edge_deg;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    phys::JointAngles q;
    if ( !leg->motors().readJointAnglesRad( q ) )
      continue; // stale: the robot's own health check deals with a drive that stops answering

    // The drives this group sweeps: the abduction, or the hip and the knee together.
    const int j_first = group == 0 ? 0 : 1;
    const int j_last  = group == 0 ? 0 : 2;
    const phys::JointAngles cmd = legPose( group, s_deg, params.sweep_deg, params.knee_bend_deg, bendOf( stand_q[i] ) );

    // A joint that does not follow is held by something: the leg or its weight on the floor, on the stand.
    int   worst_j   = j_first;
    Real  worst_off = 0.0f;
    for ( int j = j_first; j <= j_last; ++j )
    {
      const Real off = actuatorDeg( q, j ) - actuatorDeg( cmd, j );
      if ( std::fabs( off ) > std::fabs( worst_off ) ) { worst_off = off; worst_j = j; }
    }
    if ( std::fabs( worst_off ) > params.max_follow_err_deg )
    {
      if ( follow_bad_since_s[i] < 0.0 )
        follow_bad_since_s[i] = time;
      else if ( time - follow_bad_since_s[i] > params.max_follow_s )
      {
        char why[96];
        snprintf( why, sizeof(why), "%s %s stuck %0.1f deg off; is the leg or its weight touching something?",
                  LEG_SHORT[i], JOINT_SHORT[worst_j], worst_off );
        abort( why );
        return;
      }
    }
    else
      follow_bad_since_s[i] = -1.0;

    if ( !use )
      continue;

    LegActuatorTorques tau;
    if ( !leg->motors().readDriveTorquesNm( tau, MAX_IQ_AGE_MS ) )
      continue;

    for ( int j = j_first; j <= j_last; ++j )
    {
      const Real y = j == 0 ? tau.t0 : j == 1 ? tau.t1 : tau.t2;
      fit[i][j][pass].add( DEG2RAD( actuatorDeg( q, j ) ), dir, y );
    }
  }
}

bool ZeroCalibrationController::checkInAir()
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    LegActuatorTorques tau;
    if ( !leg->motors().readDriveTorquesNm( tau, MAX_IQ_AGE_MS ) )
    {
      DOG_LOG_ERR( "ZeroCal: no current readings from %s - not started", leg->name() );
      return false;
    }

    const Real worst = std::max( std::fabs( tau.t1 ), std::fabs( tau.t2 ) );
    if ( worst > params.max_air_torque_nm )
    {
      DOG_LOG_ERR( "ZeroCal: %s carries %0.1f N*m - are the feet in the air? Not started (a hanging leg needs well under %0.1f)",
                   leg->name(), worst, params.max_air_torque_nm );
      return false;
    }
  }
  return true;
}

bool ZeroCalibrationController::confirmWeights( double time )
{
  if ( phase != Phase::WAIT_WEIGHTS )
    return false;

  setPhase( Phase::SETTLE, time );
  setStatus( "Zero: weights on, wait..." );
  DOG_LOG( "ZeroCal: weights on - the second pass starts in %0.0f s, when they have stopped swinging", params.settle_s );
  return true;
}

void ZeroCalibrationController::abort( char const* why )
{
  if ( why )
    DOG_LOG_ERR( "ZeroCal: %s - stopped", why );   // the cause first: the screen shows only the beginning
  aborted        = true;
  stop_requested = true;   // the stop itself is the first thing update() does
}

void ZeroCalibrationController::setStatus( char const* fmt, ... )
{
  char s[sizeof(status_text)];
  va_list args;
  va_start( args, fmt );
  vsnprintf( s, sizeof(s), fmt, args );
  va_end( args );

  bool same = true;
  for ( size_t k = 0; k < sizeof(s); ++k )
  {
    if ( s[k] != status_text[k] ) { same = false; break; }
    if ( !s[k] ) break;
  }
  if ( same )
    return;

  snprintf( status_text, sizeof(status_text), "%s", s );
  ++status_version;
}

void ZeroCalibrationController::updateProgress( double time )
{
  const Real one_way = sweepTime();
  Real f = 0.0f;
  if      ( phase == Phase::UP )         f = Real( 0.5 ) * std::min( Real( 1 ), (Real)phaseT( time ) / one_way );
  else if ( phase == Phase::DWELL_HIGH ) f = 0.5f;
  else if ( phase == Phase::DOWN )       f = Real( 0.5 ) + Real( 0.5 ) * std::min( Real( 1 ), (Real)phaseT( time ) / one_way );

  const int percent = 5 * (int)( 20.0f * ( group + f ) / GROUPS ); // in steps of 5: a redraw of the status line every ~2 s at most
  if ( percent == shown_percent )
    return;

  shown_percent = percent;
  setStatus( "Zero %d/2 %s %d%%", pass + 1, GROUP_NAMES[group], percent );
}

bool ZeroCalibrationController::update( double time )
{
  if ( phase == Phase::IDLE || phase == Phase::DONE )
    return true;

  if ( stop_requested && phase != Phase::TO_STAND )
  {
    DOG_LOG( "ZeroCal: back to the stand pose - nothing measured is kept" );
    aborted = true;

    if ( !beginMove( stand_q, time ) )
      return false;
    setPhase( Phase::TO_STAND, time );
    setStatus( "" );
  }

  switch ( phase )
  {
  case Phase::FADE:
    {
      // RobotDog fades the gravity feed-forward out in this mode: a leg in the air carries nothing,
      // and the drives' angles must be the links' (no wind-up lead, see LegActuatorsGim::Setup::hip_knee_stiffness_nm_per_rad).
      bool faded = true;
      for ( RobotDog_Leg* leg : legs )
        if ( leg->isActive() )
        {
          LegActuatorTorques const& ff = leg->feedForwardTorquesNm();
          if ( std::fabs( ff.t0 ) > 1e-4f || std::fabs( ff.t1 ) > 1e-4f || std::fabs( ff.t2 ) > 1e-4f )
            faded = false;
        }

      if ( !faded )
      {
        if ( phaseT( time ) > FADE_TIMEOUT_S )
          abort( "feed-forward did not fade out" );
        break;
      }

      phys::JointAngles targets[LEGS_COUNT];
      for ( int i = 0; i < LEGS_COUNT; ++i )
        targets[i] = legPose( group, -params.sweep_deg, params.sweep_deg, params.knee_bend_deg, bendOf( stand_q[i] ) );
      if ( !beginMove( targets, time ) )
        return false;
      setPhase( Phase::TO_START, time );
    }
    break;

  case Phase::TO_START:
    if ( !ramp.update( legs, time ) )
      return false;
    if ( !ramp.isRunning() )
      setPhase( Phase::DWELL_LOW, time );
    break;

  case Phase::DWELL_LOW:
    if ( phaseT( time ) >= params.dwell_s )
    {
      if ( pass == 0 && group == 0 && !checkInAir() )
      {
        abort( nullptr ); // checkInAir() has said why
        break;
      }
      for ( double& t : follow_bad_since_s )
        t = -1.0;
      setPhase( Phase::UP, time );
    }
    break;

  case Phase::UP:
  case Phase::DOWN:
    {
      const bool up = phase == Phase::UP;
      const Real s  = commandedSweepDeg( time );
      if ( !commandSweep( s ) )
        return false;

      collect( s, up ? 1.0 : -1.0, time );
      if ( stop_requested )
        break; // collect() found a blocked joint: the stop comes next tick

      if ( phaseT( time ) < sweepTime() )
        break;

      if ( up )
      {
        setPhase( Phase::DWELL_HIGH, time );
        break;
      }

      // This group of every leg is done, both ways.
      if ( ++group < GROUPS )
      {
        phys::JointAngles targets[LEGS_COUNT];
        for ( int i = 0; i < LEGS_COUNT; ++i )
          targets[i] = legPose( group, -params.sweep_deg, params.sweep_deg, params.knee_bend_deg, bendOf( stand_q[i] ) );
        if ( !beginMove( targets, time ) )
          return false;
        setPhase( Phase::TO_START, time );
        break;
      }

      if ( pass == 0 )
      {
        // Where the weights are fixed: the legs straight down, every drive at its zero.
        phys::JointAngles targets[LEGS_COUNT];
        for ( int i = 0; i < LEGS_COUNT; ++i )
          targets[i] = legPose( 0, 0.0f, params.sweep_deg, params.knee_bend_deg, bendOf( stand_q[i] ) );
        if ( !beginMove( targets, time ) )
          return false;
        setPhase( Phase::TO_WAIT, time );
        break;
      }

      compute();
      report();

      if ( !beginMove( stand_q, time ) )
        return false;
      setPhase( Phase::TO_STAND, time );
      setStatus( "" );
    }
    break;

  case Phase::DWELL_HIGH:
    if ( phaseT( time ) >= params.dwell_s )
      setPhase( Phase::DOWN, time );
    break;

  case Phase::TO_WAIT:
    if ( !ramp.update( legs, time ) )
      return false;
    if ( !ramp.isRunning() )
    {
      setPhase( Phase::WAIT_WEIGHTS, time );
      setStatus( "fix %0.1f kg to each foot, OK", params.weight_kg );
      DOG_LOG( "ZeroCal: pass 1 done. Fix %0.1f kg to every foot - its centre of mass on the line of the shin, %0.0f mm past the end "
               "of the foot - free of the floor and the stand, then OK on \"Zero Calibration\"",
               params.weight_kg, params.weight_beyond_foot_end_m * 1000.0f );
    }
    break;

  case Phase::WAIT_WEIGHTS:
    break; // holding; confirmWeights() moves on

  case Phase::SETTLE:
    if ( phaseT( time ) >= params.settle_s )
    {
      pass  = 1;
      group = 0;
      shown_percent = -1;

      phys::JointAngles targets[LEGS_COUNT];
      for ( int i = 0; i < LEGS_COUNT; ++i )
        targets[i] = legPose( group, -params.sweep_deg, params.sweep_deg, params.knee_bend_deg, bendOf( stand_q[i] ) );
      if ( !beginMove( targets, time ) )
        return false;
      setPhase( Phase::TO_START, time );
    }
    break;

  case Phase::TO_STAND:
    if ( !ramp.update( legs, time ) )
      return false;
    if ( !ramp.isRunning() )
    {
      setPhase( Phase::DONE, time );
      DOG_LOG( "ZeroCal: back at the stand pose%s", aborted ? "" : " - take the weights off" );
    }
    break;

  default:
    break;
  }

  if ( phase == Phase::TO_START || phase == Phase::DWELL_LOW || phase == Phase::UP || phase == Phase::DWELL_HIGH || phase == Phase::DOWN )
    updateProgress( time );

  return true;
}

// ------------------------------------------------------------------------------------------------- the numbers

// The weight's centre of mass sits on the line of the shin, `past` beyond the foot's centre. Its force reaches the hip drive at the knee
// (the knee drive holds the shin's moment against the body), so the hip's lever is the thigh; the knee's is the shin and the rest.
Real ZeroCalibrationController::arm( RobotDog_Leg const& leg, int joint, phys::JointAngles const& at_q ) const
{
  const Real past = params.foot_radius_m + params.weight_beyond_foot_end_m;

  if ( joint == 1 ) return leg.kinematics().thighLen();
  if ( joint == 2 ) return leg.kinematics().shinLen() + past;

  // The abduction: from its axis (the leg's origin, along x) to the weight, in the plane across the axis.
  const Vector3 f  = leg.kinematics().forward( at_q );
  const Real    a2 = at_q.q1 + at_q.q2;
  const Real    y  = f.y;
  const Real    z  = f.z - past * std::cos( a2 ); // the shin's line carried on down (at q0 = 0, near enough at its +-sweep)
  return std::sqrt( y * y + z * z );
}

void ZeroCalibrationController::compute()
{
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    RobotDog_Leg const* leg = legs[i];
    if ( !leg->isActive() )
      continue;

    for ( int j = 0; j < JOINTS; ++j )
    {
      Result& r = results[i][j];
      r = Result();

      double pa[2], pb[2], ca[2][2], cb[2][2];
      if ( !fit[i][j][0].solve( pa, ca ) || !fit[i][j][1].solve( pb, cb ) )
        continue;

      // The weights alone: P sin(a) + Q cos(a) = A sin(a - zero), so P = A cos(zero), Q = -A sin(zero).
      // atan, not atan2: the drive's sign is its own (see readDriveTorquesNm()), and the zero is near 0 either way.
      const double dp = pb[0] - pa[0];
      const double dq = pb[1] - pa[1];
      const double a2 = dp * dp + dq * dq;
      if ( !( a2 > 1e-12 ) )
        continue;

      const double zero = std::atan( -dq / dp );

      const double gp = dq / a2, gq = -dp / a2;   // d zero / d(P, Q)
      double var = 0.0;
      for ( int u = 0; u < 2; ++u )
        for ( int v = 0; v < 2; ++v )
          var += ( u ? gq : gp ) * ( ca[u][v] + cb[u][v] ) * ( v ? gq : gp );

      const phys::JointAngles at = legPose( groupOf( j ), 0.0f, params.sweep_deg, params.knee_bend_deg, bendOf( stand_q[i] ) );
      const Real lever = arm( *leg, j, at );

      r.measured  = true;
      r.zero_deg  = (Real)RAD2DEG( zero );
      r.sigma_deg = (Real)RAD2DEG( std::sqrt( std::max( 0.0, var ) ) );
      r.weight_kg = lever > 1e-3f ? (Real)( std::sqrt( a2 ) / ( GRAVITY_M_S2 * lever * params.seen_scale[j] ) ) : 0.0f;
      r.valid     = std::fabs( r.weight_kg - params.weight_kg ) <= params.weight_tolerance * params.weight_kg;
    }
  }

  ++results_version;
}

static Real wrap180( Real deg )
{
  while ( deg >   180.0f ) deg -= 360.0f;
  while ( deg <= -180.0f ) deg += 360.0f;
  return deg;
}

void ZeroCalibrationController::report() const
{
  DOG_LOG( "ZeroCal: ---- results: what every drive reads (deg) when its link points straight down; the weight it saw in brackets" );
  DOG_LOG( "ZeroCal: (the weight is divided by seen_scale %0.2f / %0.2f / %0.2f: what each kind of drive sees of %0.1f kg, measured)",
           params.seen_scale[0], params.seen_scale[1], params.seen_scale[2], params.weight_kg );
  DOG_LOG( "ZeroCal:       abduction              hip                    knee" );

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !legs[i]->isActive() )
      continue;

    char cell[JOINTS][32];
    for ( int j = 0; j < JOINTS; ++j )
    {
      Result const& r = results[i][j];
      if ( r.measured )
        snprintf( cell[j], sizeof(cell[j]), "%+6.2f +-%0.2f (%0.2f kg)%s", r.zero_deg, r.sigma_deg, r.weight_kg, r.valid ? "" : "!" );
      else
        snprintf( cell[j], sizeof(cell[j]), "     -- not measured   " );
    }
    DOG_LOG( "ZeroCal: %s  %s  %s  %s", LEG_SHORT[i], cell[0], cell[1], cell[2] );
  }

  // Short lines for the screen's error panel: what cannot be trusted.
  for ( int i = 0; i < LEGS_COUNT; ++i )
    for ( int j = 0; j < JOINTS; ++j )
    {
      if ( !legs[i]->isActive() )
        continue;
      Result const& r = results[i][j];
      if ( !r.measured )
        DOG_LOG_ERR( "ZeroCal: %s %s not measured - too few current readings", LEG_SHORT[i], JOINT_SHORT[j] );
      else if ( !r.valid )
        DOG_LOG_ERR( "ZeroCal: %s %s saw %0.2f kg, not %0.1f - weight missing or touching? (not to be used)",
                     LEG_SHORT[i], JOINT_SHORT[j], r.weight_kg, params.weight_kg );
    }

#if defined(DOG_PLATFORM_STM32)
  // The drive's joint angle is (its own angle, signed) - addon: a link that reads z where it truly is at 0 needs addon + z.
  // The addons in use may have been unwrapped by whole output turns at the start-up (ODriveAxis::alignZeroToJointRange()): back into +-180.
  DOG_LOG( "ZeroCal: ---- for makeRobotWiring() in robot_wiring.cpp (new addon = the one in use + the zero above):" );
  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    if ( !legs[i]->isActive() )
      continue;

    for ( int j = 0; j < JOINTS; ++j )
    {
      Result const& r = results[i][j];
      const Real old_deg = wrap180( legs[i]->motors().drive( j ).angleAddonDeg() );

      if ( r.valid )
        DOG_LOG( "  s.%s.motor%d_angle_addon_deg = %7.2ff;   // was %0.2f, zero %+0.2f +-%0.2f deg", LEG_WIRING[i], j,
                 wrap180( old_deg + r.zero_deg ), old_deg, r.zero_deg, r.sigma_deg );
      else
        DOG_LOG( "  // s.%s.motor%d_angle_addon_deg - keep %0.2f: %s", LEG_WIRING[i], j, old_deg,
                 r.measured ? "the weight it saw does not fit" : "not measured" );
    }
  }
#else
  (void)LEG_WIRING;
  (void)wrap180;
#endif

  DOG_LOG( "ZeroCal: the body must have been level - a tilt goes straight into the hips (pitch) or the abductions (roll)" );
}
