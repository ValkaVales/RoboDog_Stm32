#include "gait_generator.h"
#include <MyMath/common/base.h>
#include <Dbg/dbg.h>
#include <math.h>


GaitGenerator::GaitGenerator( DogGaitType type )
{
  params = makeGaitParams( type );
  transition_from_params = params;

  phase_addon_on_switch.fill( 0.0 );
  stance_hold_active.fill( false );
}

GaitParams GaitGenerator::makeGaitParams( DogGaitType type )
{
  GaitParams p;

  p.gait_type = type;

  p.lateral_offset = 0.0f;
  p.neutral_x      = 0.0f;
  p.neutral_y      = 0.0f;

  p.lateral_sway_amp      = 0.0f;
  p.longitudinal_sway_amp = 0.0f;

  switch ( type )
  {
  case DogGaitType::CRAWL1:
    p.period         = 5.0f;
    p.duty_factor    = 0.8f;

    p.swing_peak_pos           = 0.75f;
    p.swing_front_arrive_phase = 0.9f;

    p.step_height     = 0.06f;
    p.step_length_x   = 0.25f;
    p.step_length_y   = 0.0f;

    p.body_height     = 0.24f;

    p.lateral_sway_amp      = 0.06f;
    p.longitudinal_sway_amp = 0.05f;

    //p.neutral_x       = -0.050;
    break;
  case DogGaitType::CRAWL2:
    p.period         = 5.0f;
    p.duty_factor    = 0.75f;

    p.swing_peak_pos           = 0.75f;
    p.swing_front_arrive_phase = 0.8f;

    p.step_height     = 0.06f;
    p.step_length_x   = 0.3f;
    p.step_length_y   = 0.0f;

    p.body_height     = 0.24f;

    p.lateral_sway_amp      = 0.06f;
    p.longitudinal_sway_amp = 0.05f;

    p.neutral_x       = -0.05f;
    break;
  case DogGaitType::CRAWL3:
    p.period          = 5.0f;
    p.duty_factor     = 0.75f;

    p.swing_peak_pos           = 0.75f;
    p.swing_front_arrive_phase = 0.99f;

    p.step_height     = 0.07f;
    p.step_length_x   = 0.32f;
    p.step_length_y   = 0.0f;

    p.body_height = 0.24f;// 28;

    p.lateral_sway_amp      = 0.05f;
    p.longitudinal_sway_amp = 0.02f;
    break;
  case DogGaitType::CRAWL4:
    p.period          = 8.0f;
    p.duty_factor     = 0.75f;

    p.swing_peak_pos           = 0.75f;
    p.swing_front_arrive_phase = 0.99f;

    p.step_height     = 0.07f;
    p.step_length_x   = 0.44f;
    p.step_length_y   = 0.0f;

    p.body_height = 0.24f;// 6;// 28;

    p.lateral_sway_amp      = 0.05f;
    p.longitudinal_sway_amp = 0.02f;
    break;

  case DogGaitType::WALK1:
    p.period          = 3.0f;
    p.duty_factor     = 0.75f;

    p.swing_peak_pos            = 0.75f;
    p.swing_front_arrive_phase  = 0.8f;

    p.step_height     = 0.07f;
    p.step_length_x   = 0.22f;
    p.step_length_y   = 0.0f;

    p.body_height = 0.28f;

    p.lateral_sway_amp      = 0.05;
    p.longitudinal_sway_amp = 0.02;
    break;
  case DogGaitType::WALK2:
    p.period          = 3.0f;
    p.duty_factor     = 0.75f;

    p.swing_peak_pos           = 0.75f;
    p.swing_front_arrive_phase = 0.8f;

    p.step_height     = 0.07f;
    p.step_length_x   = 0.24f;
    p.step_length_y   = 0.0f;

    p.body_height     = 0.28f;

    p.lateral_sway_amp      = 0.06f;
    p.longitudinal_sway_amp = 0.02f;
    break;
  case DogGaitType::WALK3:
    p.period          = 4.0f;
    p.duty_factor     = 0.75f;

    p.swing_peak_pos           = 0.75f;
    p.swing_front_arrive_phase = 0.8f;// 92;

    p.step_height     = 0.07f;
    p.step_length_x   = 0.23f;
    p.step_length_y   = 0.0f;

    p.body_height     = 0.28f;

    p.lateral_sway_amp      = 0.02f;
    p.longitudinal_sway_amp = 0.1f;
    break;
  case DogGaitType::WALK4:
    p.period          = 4.0f;
    p.duty_factor     = 0.75f;

    p.swing_peak_pos           = 0.75f;
    p.swing_front_arrive_phase = 0.8f;// 92;

    p.step_height     = 0.07f;
    p.step_length_x   = 0.22f;
    p.step_length_y   = 0.0f;

    p.body_height     = 0.28f;

    p.lateral_sway_amp      = 0.07f;
    p.longitudinal_sway_amp = 0.03f;
    break;
  case DogGaitType::TROT:
    p.period          = 1.2f;
    p.duty_factor     = 0.5f;

    p.swing_peak_pos           = 0.6f;
    p.swing_front_arrive_phase = 0.88f;

    p.step_height     = 0.1f;
    p.step_length_x   = 0.3f;
    p.step_length_y   = 0.0f;

    p.body_height     = 0.31f;
    break;
  case DogGaitType::GALLOP:
    p.period          = 0.8f;// 0.35;
    p.duty_factor     = 0.5f;

    p.swing_peak_pos           = 0.65f;
    p.swing_front_arrive_phase = 0.9f; // за первые 90% swing-фазы стопа переносится вперёд, а последние 10% в основном опускается вниз

    p.step_height     = 0.09f;
    p.step_length_x   = 0.32f;
    p.step_length_y   = 0.0f;

    p.body_height     = 0.315f;
    break;
  }

  //p.step_length_x = 0.0f;

  return p;
}


static float lerpFloat( float a, float b, float t )
{
  return a * ( 1.0f - t ) + b * t;
}

GaitParams GaitGenerator::blendGaitParams(
  GaitParams const& a,
  GaitParams const& b,
  float t
)
{
  toRange( t, 0.0f, 1.0f );

  GaitParams r;

  // Discrete part: the active rhythm/phase pattern is already the new gait.
  r.gait_type = b.gait_type;

  r.period      = lerpFloat( a.period,      b.period,      t );
  r.duty_factor = lerpFloat( a.duty_factor, b.duty_factor, t );

  r.swing_peak_pos           = lerpFloat( a.swing_peak_pos,           b.swing_peak_pos,           t );
  r.swing_front_arrive_phase = lerpFloat( a.swing_front_arrive_phase, b.swing_front_arrive_phase, t );

  r.step_height   = lerpFloat( a.step_height,   b.step_height,   t );
  r.step_length_x = lerpFloat( a.step_length_x, b.step_length_x, t );
  r.step_length_y = lerpFloat( a.step_length_y, b.step_length_y, t );

  r.body_height    = lerpFloat( a.body_height,    b.body_height,    t );
  r.lateral_offset = lerpFloat( a.lateral_offset, b.lateral_offset, t );

  r.neutral_x = lerpFloat( a.neutral_x, b.neutral_x, t );
  r.neutral_y = lerpFloat( a.neutral_y, b.neutral_y, t );

  r.lateral_sway_amp      = lerpFloat( a.lateral_sway_amp,      b.lateral_sway_amp,      t );
  r.longitudinal_sway_amp = lerpFloat( a.longitudinal_sway_amp, b.longitudinal_sway_amp, t );

  return r;
}


float GaitGenerator::getTransitionBlendK( float global_time ) const
{
  if ( !switch_active )
    return 1.0f;

  float t = ( global_time - switch_start_time ) / switch_duration;
  toRange( t, 0.0f, 1.0f );

  return smooth01( t );
}

GaitParams GaitGenerator::getCurrentGeomParams( float global_time ) const
{
  if ( !switch_active )
    return params;

  float k = getTransitionBlendK( global_time );

  if ( k >= 1.0f )
    return params;

  return blendGaitParams( transition_from_params, params, k );
}

void GaitGenerator::setGaitTypeHard( DogGaitType type )
{
  params = makeGaitParams( type );
  transition_from_params = params;

  phase_addon_on_switch.fill( 0.0f );
  stance_hold_active.fill( false );

  switch_active = false;
}


void GaitGenerator::setGaitTypeSmooth(
  DogGaitType new_type,
  float global_time
)
{
  if ( params.gait_type == new_type )
    return;

  GaitParams old_phase_params = params;
  GaitParams old_geom_params  = getCurrentGeomParams( global_time );
  GaitParams new_params = makeGaitParams( new_type );

  GaitCommand zero_cmd;
  zero_cmd.vx       = 0.0f;
  zero_cmd.vy       = 0.0f;
  zero_cmd.yaw_rate = 0.0f;

  for ( int i = 0; i < 4; ++i )
  {
    DogLegId leg_id = static_cast<DogLegId>( i );

    float old_addon = getCurrentPhaseAddon( leg_id, global_time );

    float old_phase = calcPhase(
      old_phase_params,
      leg_id,
      global_time,
      old_addon
    );

    GaitPhaseInfo old_info = decodePhase(
      old_phase_params,
      old_phase
    );

    Vector3f old_target = evalFootTargetByPhaseInfo(
      old_geom_params,
      leg_id,
      old_info,
      zero_cmd
    );

    float desired_new_phase = encodePhase(
      new_params,
      old_info
    );

    float canonical_new_phase = calcPhase(
      new_params,
      leg_id,
      global_time,
      0.0
    );

    phase_addon_on_switch[ i ] = wrapSigned01(
      desired_new_phase - canonical_new_phase
    );

    // If the foot was standing on the ground, do not let the new gait
    // pull it forward along the ground. Keep it locked until the new
    // stance trajectory catches this point from the correct side.
    if ( !old_info.is_swing )
    {
      stance_hold_pos[ i ]    = old_target;
      stance_hold_active[ i ] = true;
    }
    else
    {
      stance_hold_active[ i ] = false;
    }
  }

  transition_from_params = old_geom_params;
  params = new_params;

  switch_start_time = global_time;
  switch_active     = true;
}

// "Затухание": Тут phase_addon постепенно уходит в ноль.
// Значит, после перехода походка не остаётся в “искажённой” фазировке навсегда, а плавно приходит к нормальному TROT, WALK, GALLOP и так далее.
float GaitGenerator::getCurrentPhaseAddon(
  DogLegId leg_id,
  float global_time
) const
{
  if ( !switch_active )
    return 0.0f;

  float t = getTransitionBlendK( global_time );

  if ( t <= 0.0f )
    return phase_addon_on_switch[ static_cast<int>( leg_id ) ];

  if ( t >= 1.0f )
    return 0.0f;

  float k = 1.0f - smooth01( t );

  return phase_addon_on_switch[ static_cast<int>( leg_id ) ] * k;
}



float GaitGenerator::smooth01( float t )
{
  toRange( t, 0.0f, 1.0f );
  return t * t * (3.0f - 2.0f * t);
}

float GaitGenerator::swingXProgress01( float t, float arrive_phase )
{
  toRange( t, 0.0f, 1.0f );
  toRange( arrive_phase, 0.05f, 1.0f );

  if ( t >= arrive_phase )
    return 1.0f;

  return smooth01( t / arrive_phase );
}

float GaitGenerator::parabola01( float t )
{
  // 0 -> 0, 0.5 -> 1, 1 -> 0
  return 4.0f * t * (1.0f - t);
}

float GaitGenerator::skewedBump01( float t, float peak_pos )
{
  toRange( t, 0.0f, 1.0f );
  toRange( peak_pos, 0.05f, 0.95f );

  if ( t < peak_pos )
  {
    float u = t / peak_pos;
    return smooth01( u );
  }

  float u = ( t - peak_pos ) / ( 1.0f - peak_pos );
  return 1.0f - smooth01( u );
}

Vector3f GaitGenerator::lerpVector3( Vector3f const& a, Vector3f const& b, float t )
{
  return a * (1.0f - t) + b * t;
}

float GaitGenerator::getPhaseOffset(
  DogGaitType gait_type,
  DogLegId leg_id
)
{
  switch ( gait_type )
  {
  case DogGaitType::TROT:
    switch ( leg_id )
    {
    case DogLegId::FrontLeft:  return 0.0f;
    case DogLegId::RearRight:  return 0.0f;
    case DogLegId::FrontRight: return 0.5f;
    case DogLegId::RearLeft:   return 0.5f;
    }
    break;

  case DogGaitType::CRAWL1:
  case DogGaitType::CRAWL2:
  case DogGaitType::CRAWL3:
  case DogGaitType::CRAWL4:
  case DogGaitType::WALK1:
  case DogGaitType::WALK2:
    switch ( leg_id ) // Латеральная последовательность
    {
    case DogLegId::RearLeft:   return 0.75f;
    case DogLegId::FrontLeft:  return 0.50f;
    case DogLegId::RearRight:  return 0.25f;
    case DogLegId::FrontRight: return 0.00f;
    }
    break;

  case DogGaitType::WALK3:
    switch ( leg_id ) // Латеральная последовательность
    {
    case DogLegId::RearLeft:   return 0.75f;
    case DogLegId::RearRight:  return 0.50f;
    case DogLegId::FrontLeft:  return 0.25f;
    case DogLegId::FrontRight: return 0.00f;
    }
    break;

  case DogGaitType::WALK4:
  case DogGaitType::GALLOP:
  default:
    switch ( leg_id )
    {
    case DogLegId::FrontLeft:  return 0.00f;
    case DogLegId::RearRight:  return 0.25f;
    case DogLegId::FrontRight: return 0.50f;
    case DogLegId::RearLeft:   return 0.75f;
    }
    break;
  }

  return 0.0f;
}


float GaitGenerator::calcPhase(
  GaitParams const& p,
  DogLegId leg_id,
  float global_time,
  float phase_addon
)
{
  float base_phase = global_time / p.period;

  return wrap01(
    base_phase +
    getPhaseOffset( p.gait_type, leg_id ) +
    phase_addon
  );
}

float GaitGenerator::wrapSigned01( float x )
{
  x = fmodf( x + 0.5f, 1.0f );

  if ( x < 0.0f )
    x += 1.0f;

  return x - 0.5f;
}


GaitPhaseInfo GaitGenerator::decodePhase(
  GaitParams const& p,
  float phase
)
{
  MyAssert( p.duty_factor >= 0.01f && p.duty_factor <= 0.99f );

  GaitPhaseInfo info;

  if ( phase < p.duty_factor )
  {
    info.is_swing    = false;
    info.local_phase = phase / p.duty_factor;
  }
  else
  {
    info.is_swing    = true;
    info.local_phase = ( phase - p.duty_factor ) / ( 1.0 - p.duty_factor );
  }

  toRange( info.local_phase, 0.0f, 1.0f );

  return info;
}

float GaitGenerator::encodePhase(
  GaitParams const& p,
  GaitPhaseInfo const& info
)
{
  float t = info.local_phase;
  toRange( t, 0.0f, 1.0f );

  if ( info.is_swing )
    return p.duty_factor + t * ( 1.0f - p.duty_factor );

  return t * p.duty_factor;
}

Vector3f GaitGenerator::getNeutralFootPos(
  GaitParams const& p,
  DogLegId leg_id
)
{
  Vector3f res;

  res.x = p.neutral_x;

  float side = 0.0f;

  switch ( leg_id )
  {
  case DogLegId::FrontLeft:
  case DogLegId::RearLeft:
    side = +1.0f;
    break;

  case DogLegId::FrontRight:
  case DogLegId::RearRight:
    side = -1.0f;
    break;
  }

  res.y = p.neutral_y + side * p.lateral_offset;
  res.z = -p.body_height;

  return res;
}


Vector3f GaitGenerator::evalStance(
  GaitParams const& p,
  DogLegId leg_id,
  float local_phase,
  GaitCommand const& cmd
)
{
  Vector3f neutral = getNeutralFootPos( p, leg_id );

  float s = local_phase;

  float step_x = p.step_length_x;
  float step_y = p.step_length_y;

  // TODO: bind to cmd.vx/cmd.vy
  float x_front = neutral.x + 0.5f * step_x;
  float x_back  = neutral.x - 0.5f * step_x;

  float y_outer = neutral.y + 0.5f * step_y;
  float y_inner = neutral.y - 0.5f * step_y;

  Vector3f p0( x_front, y_outer, neutral.z );
  Vector3f p1( x_back,  y_inner, neutral.z );

  return lerpVector3( p0, p1, s );
}

Vector3f GaitGenerator::evalSwing(
  GaitParams const& p,
  DogLegId leg_id,
  float local_phase,
  GaitCommand const& cmd
)
{
  Vector3f neutral = getNeutralFootPos( p, leg_id );

  //float s = smooth01( local_phase );
  float t  = local_phase;
  float sx = swingXProgress01( t, p.swing_front_arrive_phase );

  float step_x = p.step_length_x;
  float step_y = p.step_length_y;

  float x_back  = neutral.x - 0.5f * step_x;
  float x_front = neutral.x + 0.5f * step_x;

  float y_inner = neutral.y - 0.5f * step_y;
  float y_outer = neutral.y + 0.5f * step_y;

  Vector3f p0( x_back,  y_inner, neutral.z );
  Vector3f p1( x_front, y_outer, neutral.z );

  Vector3f res = lerpVector3( p0, p1, sx );

  // Подъём стопы
  //res.z += p.step_height * parabola01( s );
  res.z += p.step_height * skewedBump01( t, p.swing_peak_pos );

  return res;
}

// -------------------------------------------------------------------------------------------------- перевал корпуса, смещение центра тяжести влево-вправо
float GaitGenerator::swaySwingWeight( float lp )
{
  // 0 в начале/конце swing, ~1 в середине, с плато — чтобы корпус держался над опорой почти весь swing, а не «клевал» на стыках.
  toRange( lp, 0.0f, 1.0f );

  const float RAMP     = 0.2f;
  const float INV_RAMP = 1.0f - RAMP;

  if ( lp <     RAMP ) return        smooth01(  lp             / RAMP );
  if ( lp > INV_RAMP ) return 1.0f - smooth01( (lp - INV_RAMP) / RAMP );

  return 1.0f;
}

Vector3f GaitGenerator::getBodyShift( float global_time, GaitCommand const& cmd ) const
{
  GaitParams geom = getCurrentGeomParams( global_time );

  // Общая base-фаза цикла (как в calcPhase: то же деление на period).
  float base_phase = wrap01( global_time / params.period );

  struct Key { float phase; Vector3f shift; };
  Key keys[4];

  for ( int i = 0; i < 4; ++i )
  {
    DogLegId leg = static_cast<DogLegId>( i );

    float offset = getPhaseOffset( params.gait_type, leg );

    // Центр swing-окна этой ноги в base-фазе.
    // Окно в base-фазе: [duty - offset, 1 - offset], центр = (1+duty)/2 - offset.
    float center = wrap01( ( 1.0 + params.duty_factor ) * 0.5 - offset );

    float side_x = 0.0f;// (leg == DogLegId::FrontLeft || leg == DogLegId::FrontRight) ? +1.0 : -1.0;
    float side_y = 0.0f;// (leg == DogLegId::FrontRight || leg == DogLegId::RearRight) ? +1.0 : -1.0;

    switch ( leg )
    {
    case DogLegId::FrontLeft:
      side_x = +1.0f;
      side_y = -1.0f;
      break;
    case DogLegId::FrontRight:
      side_x = +1.0f;
      side_y = +1.0f;
      break;
    case DogLegId::RearRight:
      side_x = -1.0f;
      side_y = +1.0f;
      break;
    case DogLegId::RearLeft:
      side_x = -1.0f;
      side_y = -1.0f;
      break;
    }

    // Полное целевое смещение корпуса, когда ИМЕННО эта нога в воздухе.
    keys[i].phase = center;
    keys[i].shift = Vector3f(
      -geom.longitudinal_sway_amp * side_x,
      -geom.lateral_sway_amp      * side_y,
      0.0f
    );
  }

  // Сортировка 4 ключей по фазе (n=4, можно наивно).
  for ( int a = 0; a < 4; ++a )
    for ( int b = a + 1; b < 4; ++b )
      if ( keys[b].phase < keys[a].phase )
      {
        Key tmp = keys[a];
        keys[a] = keys[b];
        keys[b] = tmp;
      }

  // Сегмент [keys[i0], keys[i0+1]] (по кругу), содержащий base_phase.
  int i0 = 3; // по умолчанию — «обёрточный» сегмент между последним и первым
  for ( int i = 0; i < 4; ++i )
    if ( base_phase >= keys[i].phase )
      i0 = i;

  int i1 = ( i0 + 1 ) % 4;

  float seg = wrap01( keys[i1].phase - keys[i0].phase ); // длина сегмента, > 0
  float rel = wrap01( base_phase - keys[i0].phase );

  float t = ( seg > EPSILON ) ? rel / seg : 0.0f;
  applyMax( t, 1.0f );
  //t = smooth01( t );

  return lerpVector3( keys[i0].shift, keys[i1].shift, t );
}


// --------------------------------------------------------------------------------------------------
Vector3f GaitGenerator::getFootTarget(
  DogLegId leg_id,
  float global_time,
  GaitCommand const& cmd
) const
{
  GaitParams geom_params = getCurrentGeomParams( global_time );

  float phase_addon = getCurrentPhaseAddon( leg_id, global_time );

  float phase = calcPhase(
    params,
    leg_id,
    global_time,
    phase_addon
  );

  GaitPhaseInfo phase_info = decodePhase(
    params,
    phase
  );

  Vector3f raw_target = evalFootTargetByPhaseInfo(
    geom_params,
    leg_id,
    phase_info,
    cmd
  );

  Vector3f result = applyStanceHold( leg_id, phase_info, raw_target, cmd );

  // Перевал корпуса — один и тот же сдвиг для всех ног.
  // Опорные стопы стоят на земле, поэтому сдвиг цели в body-frame физически двигает сам корпус в нужную сторону.
  Vector3f body_shift = getBodyShift( global_time, cmd );
  result.x -= body_shift.x;
  result.y -= body_shift.y;

  return result;
}

Vector3f GaitGenerator::applyStanceHold(
  DogLegId leg_id,
  GaitPhaseInfo const& phase_info,
  Vector3f const& raw_target,
  GaitCommand const& cmd
) const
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

  Vector3f hold_target = stance_hold_pos[ index ];

  // For forward walking, stance target should move backward in body frame,
  // i.e. x should not increase while the foot is on the ground.
  // If later you implement backward walking, this branch reverses the rule.
  bool is_backward_command = cmd.vx < -1e-6f;

  if ( !is_backward_command )
  {
    if ( raw_target.x > hold_target.x )
      return hold_target;
  }
  else
  {
    if ( raw_target.x < hold_target.x )
      return hold_target;
  }

  // The new stance trajectory has caught the locked point from the correct side.
  // From this moment it may continue normally.
  stance_hold_active[ index ] = false;
  return raw_target;
}

Vector3f GaitGenerator::evalFootTargetByPhaseInfo(
  GaitParams const& geom_params,
  DogLegId leg_id,
  GaitPhaseInfo const& phase_info,
  GaitCommand const& cmd
)
{
  if ( phase_info.is_swing )
  {
    return evalSwing(
      geom_params,
      leg_id,
      phase_info.local_phase,
      cmd
    );
  }

  return evalStance(
    geom_params,
    leg_id,
    phase_info.local_phase,
    cmd
  );
}

Vector3f GaitGenerator::evalFootTarget(
  GaitParams const& p,
  DogLegId leg_id,
  float global_time,
  float phase_addon,
  GaitCommand const& cmd
)
{
  float phase = calcPhase(
    p,
    leg_id,
    global_time,
    phase_addon
  );

  if ( phase < p.duty_factor )
  {
    float local_phase = phase / p.duty_factor;

    return evalStance(
      p,
      leg_id,
      local_phase,
      cmd
    );
  } else
  {
    float local_phase = (phase - p.duty_factor) / (1.0f - p.duty_factor);

    return evalSwing(
      p,
      leg_id,
      local_phase,
      cmd
    );
  }
}

