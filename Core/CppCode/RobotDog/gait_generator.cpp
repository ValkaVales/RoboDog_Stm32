#include "gait_generator.h"
#include <zygo/core/assert.h>
#include <zygo/math/common/scalar.h>
#include <math.h>


GaitGenerator::GaitGenerator( DogGaitType type )
{
  params = makeGaitParams( type );
  transition_from_params = params;

  phase_addon_on_switch.fill( 0.0 );
  stance_hold_active.fill( false );
}

// Fields not mentioned in a preset keep the defaults from the GaitParams declaration.
GaitParams GaitGenerator::makeGaitParams( DogGaitType type )
{
  GaitParams p;

  p.gait_type = type;

  switch ( type )
  {
  case DogGaitType::CRAWL1:
    p.period         = 5.0;
    p.duty_factor    = 0.8;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.9;

    p.step_height     = 0.06;
    p.step_length_x   = 0.25;

    p.body_height     = 0.24;

    p.lateral_sway_amp      = 0.06;
    p.longitudinal_sway_amp = 0.05;

    //p.neutral_x       = -0.050;
    break;
  case DogGaitType::CRAWL2:
    p.period         = 5.0;
    p.duty_factor    = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.8;

    p.step_height     = 0.06;
    p.step_length_x   = 0.3;

    p.body_height     = 0.24;

    p.lateral_sway_amp      = 0.06;
    p.longitudinal_sway_amp = 0.05;

    p.neutral_x       = -0.05;
    break;

  case DogGaitType::CRAWL3:
    p.period          = 5.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.99;

    p.step_height     = 0.07;
    p.step_length_x   = 0.32;

    p.body_height = 0.24;// 28;

    p.lateral_sway_amp      = 0.05;
    p.longitudinal_sway_amp = 0.02;
    break;

  case DogGaitType::CRAWL4:
    p.period          = 8.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.99;

    p.step_height     = 0.07;
    p.step_length_x   = 0.44;

    p.body_height = 0.24;// 0.26;// 0.28;

    p.lateral_sway_amp      = 0.05;
    p.longitudinal_sway_amp = 0.02;
    break;

  case DogGaitType::WALK1:
    p.period          = 3.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos            = 0.75;
    p.swing_front_arrive_phase  = 0.8;

    p.step_height     = 0.07;
    p.step_length_x   = 0.2;//0.22;

    p.body_height     = 0.28;

    p.neutral_x       = 0.02; // ! check

    p.lateral_sway_amp      = 0.05;
    p.longitudinal_sway_amp = 0.02;
    break;

  case DogGaitType::WALK2:
    p.period          = 3.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.8;

    p.step_height     = 0.07;
    p.step_length_x   = 0.24;

    p.body_height     = 0.28;

    p.lateral_sway_amp      = 0.06;
    p.longitudinal_sway_amp = 0.02;
    break;

  case DogGaitType::WALK3:
    p.period          = 4.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.8; // 0.92

    p.step_height     = 0.07;
    p.step_length_x   = 0.23;

    p.body_height     = 0.28;

    p.lateral_sway_amp      = 0.02;
    p.longitudinal_sway_amp = 0.1;
    break;

  case DogGaitType::WALK4:
    p.period          = 4.0;
    p.duty_factor     = 0.75;

    p.swing_peak_pos           = 0.75;
    p.swing_front_arrive_phase = 0.8; // 0.92

    p.step_height     = 0.07;
    p.step_length_x   = 0.22;

    p.body_height     = 0.28;

    p.lateral_sway_amp      = 0.07;
    p.longitudinal_sway_amp = 0.03;
    break;

  case DogGaitType::TROT:
    p.period          = 2.8; // 0.5
    p.duty_factor     = 0.5;

    p.swing_peak_pos           = 0.6;
    p.swing_front_arrive_phase = 0.88;

    p.step_height     = 0.08;
    p.step_length_x   = 0.3;

    p.body_height     = 0.31;
    break;

  case DogGaitType::GALLOP:
    p.period          = 3.8; // 0.35
    p.duty_factor     = 0.5;

    p.swing_peak_pos           = 0.65;
    p.swing_front_arrive_phase = 0.9; // During the first 90% of the swing phase, the foot is carried forward, and during the last 10%, it is mainly lowered down

    p.step_height     = 0.09;
    p.step_length_x   = 0.32;

    p.body_height     = 0.315;
    break;

  case DogGaitType::CUSTOM:
    // plain GaitParams defaults
    break;
  }

  return p;
}


GaitParams GaitGenerator::blendGaitParams(
  GaitParams const& a,
  GaitParams const& b,
  Real t
)
{
  to01range( t );

  GaitParams r;

  // Discrete part: the active rhythm/phase pattern is already the new gait.
  r.gait_type = b.gait_type;

  r.period      = lerpNumber( a.period,      b.period,      t );
  r.duty_factor = lerpNumber( a.duty_factor, b.duty_factor, t );

  r.swing_peak_pos           = lerpNumber( a.swing_peak_pos,           b.swing_peak_pos,           t );
  r.swing_front_arrive_phase = lerpNumber( a.swing_front_arrive_phase, b.swing_front_arrive_phase, t );

  r.step_height   = lerpNumber( a.step_height,   b.step_height,   t );
  r.step_length_x = lerpNumber( a.step_length_x, b.step_length_x, t );
  r.step_length_y = lerpNumber( a.step_length_y, b.step_length_y, t );

  r.body_height    = lerpNumber( a.body_height,    b.body_height,    t );
  r.lateral_offset = lerpNumber( a.lateral_offset, b.lateral_offset, t );

  r.neutral_x = lerpNumber( a.neutral_x, b.neutral_x, t );
  r.neutral_y = lerpNumber( a.neutral_y, b.neutral_y, t );

  r.lateral_sway_amp      = lerpNumber( a.lateral_sway_amp,      b.lateral_sway_amp,      t );
  r.longitudinal_sway_amp = lerpNumber( a.longitudinal_sway_amp, b.longitudinal_sway_amp, t );

  return r;
}


Real GaitGenerator::getTransitionBlendK( double global_time ) const
{
  if ( !switch_active )
    return REAL_ONE;

  Real t = Real((global_time - switch_start_time) / switch_duration);
  to01range( t );

  return smooth01( t );
}

GaitParams GaitGenerator::getCurrentGeomParams( double global_time ) const
{
  if ( !switch_active )
    return params;

  Real k = getTransitionBlendK( global_time );
  if ( ge( k, REAL_ONE ) )
    return params;

  return blendGaitParams( transition_from_params, params, k );
}

void GaitGenerator::setGaitTypeHard( DogGaitType type )
{
  setParamsHard( makeGaitParams( type ) );
}

void GaitGenerator::setGaitTypeSmooth( DogGaitType type, double global_time )
{
  if ( params.gait_type == type )
    return;

  setParamsSmooth( makeGaitParams( type ), global_time );
}

void GaitGenerator::setParamsHard( GaitParams const& new_params )
{
  params = new_params;
  transition_from_params = params;

  phase_addon_on_switch.fill( REAL_ZERO );
  stance_hold_active.fill( false );

  switch_active = false;
}

void GaitGenerator::setParamsSmooth( GaitParams const& new_params, double global_time )
{
  GaitParams old_phase_params = params;
  GaitParams old_geom_params  = getCurrentGeomParams( global_time );

  GaitCommand zero_cmd;
  zero_cmd.vx       = REAL_ZERO;
  zero_cmd.vy       = REAL_ZERO;
  zero_cmd.yaw_rate = REAL_ZERO;

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    DogLegId leg_id = static_cast<DogLegId>( i );

    Real old_addon = getCurrentPhaseAddon( leg_id, global_time );
    Real old_phase = calcPhase( old_phase_params, leg_id, global_time, old_addon );

    GaitPhaseInfo old_info = decodePhase( old_phase_params, old_phase );
    Vector3 old_target = evalFootTargetByPhaseInfo( old_geom_params, leg_id, old_info, zero_cmd );

    Real desired_new_phase = encodePhase( new_params, old_info );
    Real canonical_new_phase = calcPhase( new_params, leg_id, global_time, 0.0 );

    phase_addon_on_switch[i] = fractionalPartSigned( desired_new_phase - canonical_new_phase );

    // If the foot was standing on the ground, do not let the new gait pull it forward along the ground.
    // Keep it locked until the new stance trajectory catches this point from the correct side.
    if ( !old_info.is_swing )
    {
      stance_hold_pos[ i ]    = old_target;
      stance_hold_active[ i ] = true;
    } else
    {
      stance_hold_active[ i ] = false;
    }
  }

  transition_from_params = old_geom_params;
  params = new_params;

  switch_start_time = global_time;
  switch_active     = true;
}

// "Fading": Here, phase_addon gradually fades to zero.
// This means that after the transition, the gait doesn't remain in a "distorted" phasing forever, but smoothly transitions to normal TROT, WALK, GALLOP, and so on.
Real GaitGenerator::getCurrentPhaseAddon( DogLegId leg_id, double global_time ) const
{
  if ( !switch_active )
    return REAL_ZERO;

  Real t = getTransitionBlendK( global_time );

  if ( le( t, REAL_ZERO ) )
    return phase_addon_on_switch[ static_cast<int>( leg_id ) ];

  if ( ge( t, REAL_ONE ) )
    return REAL_ZERO;

  Real k = REAL_ONE - smooth01( t );
  return phase_addon_on_switch[ static_cast<int>( leg_id ) ] * k;
}


Real GaitGenerator::smooth01( Real t )
{
  to01range( t );
  return t * t * (3.0 - 2.0 * t);
}

Real GaitGenerator::swingXProgress01( Real t, Real arrive_phase )
{
  to01range( t );
  toRange( arrive_phase, Real(0.05), REAL_ONE );

  if ( ge( t, arrive_phase ) )
    return REAL_ONE;

  return smooth01( t / arrive_phase );
}

Real GaitGenerator::skewedBump01( Real t, Real peak_pos )
{
  to01range( t );
  toRange( peak_pos, Real(0.05), Real(0.95) );

  if ( t < peak_pos )
  {
    Real u = t / peak_pos;
    return smooth01( u );
  }

  Real u = (t - peak_pos) / (REAL_ONE - peak_pos);
  return REAL_ONE - smooth01( u );
}

Real GaitGenerator::getPhaseOffset( DogGaitType gait_type, DogLegId leg_id )
{
  switch ( gait_type )
  {
  case DogGaitType::TROT:
    switch ( leg_id ) // Diagonal pairs
    {
    case DogLegId::FrontLeft:  return 0.0;
    case DogLegId::RearRight:  return 0.0;
    case DogLegId::FrontRight: return 0.5;
    case DogLegId::RearLeft:   return 0.5;
    }
    break;

  case DogGaitType::CRAWL1:
  case DogGaitType::CRAWL2:
  case DogGaitType::CRAWL3:
  case DogGaitType::CRAWL4:
  case DogGaitType::WALK1:
  case DogGaitType::WALK2:
    switch ( leg_id ) // Lateral sequence
    {
    case DogLegId::RearLeft:   return 0.75;
    case DogLegId::FrontLeft:  return 0.50;
    case DogLegId::RearRight:  return 0.25;
    case DogLegId::FrontRight: return 0.00;
    }
    break;

  case DogGaitType::WALK3:
    switch ( leg_id ) // Lateral sequence (TODO: maybe change)
    {
    case DogLegId::RearLeft:   return 0.75;
    case DogLegId::RearRight:  return 0.50;
    case DogLegId::FrontLeft:  return 0.25;
    case DogLegId::FrontRight: return 0.00;
    }
    break;

  case DogGaitType::WALK4:
  case DogGaitType::GALLOP:
  default: // including CUSTOM
    switch ( leg_id )
    {
    case DogLegId::FrontLeft:  return 0.00;
    case DogLegId::RearRight:  return 0.25;
    case DogLegId::FrontRight: return 0.50;
    case DogLegId::RearLeft:   return 0.75;
    }
    break;
  }

  return REAL_ZERO;
}


Real GaitGenerator::calcPhase( GaitParams const& p, DogLegId leg_id, double global_time, Real phase_addon )
{
  Real base_phase = Real(global_time / p.period);
  return fractionalPart( base_phase + getPhaseOffset( p.gait_type, leg_id ) + phase_addon );
}

GaitPhaseInfo GaitGenerator::decodePhase( GaitParams const& p, Real phase )
{
  ZgAssert( p.duty_factor >= 0.01f && p.duty_factor <= 0.99f );

  GaitPhaseInfo info;

  if ( phase < p.duty_factor )
  {
    info.is_swing    = false;
    info.local_phase = phase / p.duty_factor;
  } else
  {
    info.is_swing    = true;
    info.local_phase = (phase - p.duty_factor) / (REAL_ONE - p.duty_factor);
  }

  to01range( info.local_phase );
  return info;
}

Real GaitGenerator::encodePhase( GaitParams const& p, GaitPhaseInfo const& info )
{
  Real t = info.local_phase;
  to01range( t );

  if ( info.is_swing )
    return p.duty_factor + t * (REAL_ONE - p.duty_factor);

  return t * p.duty_factor;
}

Vector3 GaitGenerator::getNeutralFootPos( GaitParams const& p, DogLegId leg_id )
{
  Vector3 res;
  res.x = p.neutral_x;

  Real side = REAL_ZERO;

  switch ( leg_id )
  {
  case DogLegId::FrontLeft:
  case DogLegId::RearLeft:
    side = +REAL_ONE;
    break;

  case DogLegId::FrontRight:
  case DogLegId::RearRight:
    side = -REAL_ONE;
    break;
  }

  res.y = p.neutral_y + side * p.lateral_offset;
  res.z = -p.body_height;
  return res;
}


Vector3 GaitGenerator::evalStance( GaitParams const& p, DogLegId leg_id, Real local_phase, GaitCommand const& cmd )
{
  Vector3 neutral = getNeutralFootPos( p, leg_id );

  Real s = local_phase;

  Real step_x = p.step_length_x;
  Real step_y = p.step_length_y;

  // TODO: bind to cmd.vx/cmd.vy
  Real x_front = neutral.x + REAL_HALF * step_x;
  Real x_back  = neutral.x - REAL_HALF * step_x;

  Real y_outer = neutral.y + REAL_HALF * step_y;
  Real y_inner = neutral.y - REAL_HALF * step_y;

  Vector3 p0( x_front, y_outer, neutral.z );
  Vector3 p1( x_back,  y_inner, neutral.z );

  return Vector3::lerpVectors( p0, p1, s );
}

Vector3 GaitGenerator::evalSwing( GaitParams const& p, DogLegId leg_id, Real local_phase, GaitCommand const& cmd )
{
  Vector3 neutral = getNeutralFootPos( p, leg_id );

  Real t  = local_phase;
  Real sx = swingXProgress01( t, p.swing_front_arrive_phase );

  Real step_x = p.step_length_x;
  Real step_y = p.step_length_y;

  Real x_back  = neutral.x - REAL_HALF * step_x;
  Real x_front = neutral.x + REAL_HALF * step_x;

  Real y_inner = neutral.y - REAL_HALF * step_y;
  Real y_outer = neutral.y + REAL_HALF * step_y;

  Vector3 p0( x_back,  y_inner, neutral.z );
  Vector3 p1( x_front, y_outer, neutral.z );

  Vector3 res = Vector3::lerpVectors( p0, p1, sx );

  // foot raising
  res.z += p.step_height * skewedBump01( t, p.swing_peak_pos );

  return res;
}

// -------------------------------------------------------------------------------------------------- Shifting the center of body to the left and right
Real GaitGenerator::swaySwingWeight( Real lp )
{
  // 0 at the beginning/end of the swing,
  // ~1 in the middle, with a plateau - so that the body stays above the support for almost the entire swing, and does not "peck" at the joints.
  to01range( lp );

  const Real RAMP     = 0.2;
  const Real INV_RAMP = REAL_ONE - RAMP;

  if ( lp <     RAMP ) return       smooth01(  lp             / RAMP );
  if ( lp > INV_RAMP ) return REAL_ONE - smooth01( (lp - INV_RAMP) / RAMP );

  return REAL_ONE;
}

Vector3 GaitGenerator::getBodyShift( double global_time, GaitCommand const& cmd ) const
{
  GaitParams geom = getCurrentGeomParams( global_time );

  // Common base phase of the cycle (as in calcPhase: the same division by period).
  Real base_phase = fractionalPart( global_time / params.period );

  struct Key
  {
    Real phase;
    Vector3 shift;
  };
  Key keys[LEGS_COUNT];

  for ( int i = 0; i < LEGS_COUNT; ++i )
  {
    DogLegId leg = static_cast<DogLegId>( i );

    Real offset = getPhaseOffset( params.gait_type, leg );

    // The center of this leg's swing window in the base phase.
    // Window in the base phase: [duty - offset, 1 - offset], center = (1 + duty) / 2 - offset.
    Real center = fractionalPart((REAL_ONE + params.duty_factor) * REAL_HALF - offset);

    Real side_x = REAL_ZERO;// (leg == DogLegId::FrontLeft || leg == DogLegId::FrontRight) ? +1.0 : -1.0;
    Real side_y = REAL_ZERO;// (leg == DogLegId::FrontRight || leg == DogLegId::RearRight) ? +1.0 : -1.0;

    switch ( leg )
    {
    case DogLegId::FrontLeft:
      side_x = +REAL_ONE;
      side_y = -REAL_ONE;
      break;
    case DogLegId::FrontRight:
      side_x = +REAL_ONE;
      side_y = +REAL_ONE;
      break;
    case DogLegId::RearRight:
      side_x = -REAL_ONE;
      side_y = +REAL_ONE;
      break;
    case DogLegId::RearLeft:
      side_x = -REAL_ONE;
      side_y = -REAL_ONE;
      break;
    }

    // Full target body shift when EXACTLY this leg is in the air.
    keys[i].phase = center;
    keys[i].shift = Vector3(
      -geom.longitudinal_sway_amp * side_x,
      -geom.lateral_sway_amp      * side_y,
      REAL_ZERO
    );
  }

  // Sorting 4 keys by phase
  for ( int a = 0; a < LEGS_COUNT; ++a )
    for ( int b = a + 1; b < LEGS_COUNT; ++b )
      if ( keys[b].phase < keys[a].phase )
      {
        Key tmp = keys[a];
        keys[a] = keys[b];
        keys[b] = tmp;
      }

  // Segment [keys[i0], keys[i0+1]] (in a circle) containing base_phase.
  int i0 = 3; // by default - a "wrapper" segment between the last and the first
  for ( int i = 0; i < LEGS_COUNT; ++i )
    if ( base_phase >= keys[i].phase )
      i0 = i;

  int i1 = ( i0 + 1 ) % LEGS_COUNT;

  Real seg = fractionalPart( keys[i1].phase - keys[i0].phase ); // segment length, > 0
  Real rel = fractionalPart( base_phase - keys[i0].phase );

  Real t = ( seg > EPSILON ) ? rel / seg : REAL_ZERO;
  applyMax( t, REAL_ONE );

  return Vector3::lerpVectors( keys[i0].shift, keys[i1].shift, t );
}


// --------------------------------------------------------------------------------------------------
Vector3 GaitGenerator::getFootTarget( DogLegId leg_id, double global_time, GaitCommand const& cmd ) const
{
  GaitParams geom_params = getCurrentGeomParams( global_time );
  Real phase_addon = getCurrentPhaseAddon( leg_id, global_time );
  Real phase = calcPhase( params, leg_id, global_time, phase_addon );

  GaitPhaseInfo phase_info = decodePhase( params, phase );

  Vector3 raw_target = evalFootTargetByPhaseInfo( geom_params, leg_id, phase_info, cmd );
  Vector3 result = applyStanceHold( leg_id, phase_info, raw_target, cmd );

  // The body shift is the same for all legs.
  // The supporting feet are on the ground, so shifting the target in the body frame physically moves the body itself in the desired direction.
  Vector3 body_shift = getBodyShift( global_time, cmd );
  result.x -= body_shift.x;
  result.y -= body_shift.y;
  return result;
}

Vector3 GaitGenerator::applyStanceHold( DogLegId leg_id, GaitPhaseInfo const& phase_info, Vector3 const& raw_target, GaitCommand const& cmd ) const
{
  int index = static_cast<int>( leg_id );
  if ( !stance_hold_active[ index ] )
    return raw_target;

  // Once the leg has left stance, the hold is no longer needed.
  if ( phase_info.is_swing )
  {
    stance_hold_active[ index ] = false;
    return raw_target;
  }

  Vector3 hold_target = stance_hold_pos[ index ];

  // For forward walking, stance target should move backward in body frame,
  // i.e. x should not increase while the foot is on the ground.
  // If later you implement backward walking, this branch reverses the rule.
  bool is_backward_command = cmd.vx < -1e-6;

  if ( !is_backward_command )
  {
    if ( raw_target.x > hold_target.x )
      return hold_target;
  } else
  {
    if ( raw_target.x < hold_target.x )
      return hold_target;
  }

  // The new stance trajectory has caught the locked point from the correct side.
  // From this moment it may continue normally.
  stance_hold_active[ index ] = false;
  return raw_target;
}

Vector3 GaitGenerator::evalFootTargetByPhaseInfo( GaitParams const& p,  DogLegId leg_id, GaitPhaseInfo const& phase_info, GaitCommand const& cmd )
{
  if ( phase_info.is_swing )
    return evalSwing( p, leg_id, phase_info.local_phase, cmd );

  return evalStance( p, leg_id, phase_info.local_phase, cmd );
}

Vector3 GaitGenerator::evalFootTarget( GaitParams const& p, DogLegId leg_id, double global_time, Real phase_addon, GaitCommand const& cmd )
{
  Real phase = calcPhase( p, leg_id, global_time, phase_addon );
  GaitPhaseInfo info = decodePhase( p, phase );

  return evalFootTargetByPhaseInfo( p, leg_id, info, cmd );
}
